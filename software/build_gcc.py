"""Build the application and serial loader with GNU Arm Embedded for hosted CI."""
import argparse
from pathlib import Path
import re
import tempfile
import xml.etree.ElementTree as ET
import zipfile

from build_ota import ROOT, boot_sources, pack_images, run


def vectors(build):
    source = (ROOT / "startup_at32f402_405.s").read_text()
    table = source.split("__Vectors       DCD", 1)[1].split("\n__Vectors_End", 1)[0]
    entries = re.findall(r"\bDCD\s+(\w+)", "DCD" + table)
    if entries[:2] != ["__initial_sp", "Reset_Handler"] or entries[7] != "0x32554D49":
        raise ValueError("Unexpected Keil vector table")
    entries[0] = "_estack"
    lines = ['.section .vectors,"a",%progbits']
    lines += [f".word {entry}" for entry in entries]
    for handler in entries[2:]:
        if handler.isidentifier():
            lines += [f".weak {handler}", f".thumb_set {handler}, Default_Handler"]
    (build / "vectors.inc").write_text("\n".join(lines) + "\n")


def link_script(scatter, output):
    regions = re.findall(r"^\s*(?:LR_\w+|RW_\w+)\s+(0x\w+)\s+(0x\w+)", scatter.read_text(), re.M)
    (rom, rom_size), (ram, ram_size) = regions
    output.write_text(f"MEMORY {{ FLASH (rx) : ORIGIN = {rom}, LENGTH = {rom_size}\n"
                      f"         RAM (rwx) : ORIGIN = {ram}, LENGTH = {ram_size} }}\n"
                      + (ROOT / "gcc/sections.ld").read_text())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT.parent / "build/firmware-gcc")
    out = parser.parse_args().out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as name:
        build = Path(name)
        with zipfile.ZipFile(next((ROOT / "vendor").glob("*.pack"))) as pack:
            for member in pack.namelist():
                if member.startswith("Device/"):
                    pack.extract(member, build)
        device = build / "Device"
        vectors(build)
        project = ET.parse(ROOT / "imu_readout.uvprojx")
        app_sources = []
        for node in project.findall(".//Groups/Group/Files/File/FilePath"):
            path = node.text
            if path.endswith(".c"):
                app_sources.append(build / path.rsplit("$", 1)[1] if path.startswith("$$Device:")
                                   else ROOT / path)
        flags = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard", "-Os",
                 "-ffunction-sections", "-fdata-sections", "-ffp-contract=off",
                 "-DAT32F405KBU7_4", "-DUSE_STDPERIPH_DRIVER"]
        for inc in (device / "Include", device / "Firmware/Peripherals/inc", ROOT / "vendor/CMSIS/Core/Include", build):
            flags += ["-I", inc]
        images = {}
        targets = [("boot", boot_sources(device), ROOT / "boot/boot.sct"),
                   ("app", app_sources, ROOT / "imu_readout.sct")]
        for target, sources, scatter in targets:
            script = build / f"{target}.ld"
            elf = build / f"{target}.elf"
            binary = build / f"{target}.bin"
            link_script(scatter, script)
            run("arm-none-eabi-gcc", *flags, "-std=c99", "-nostartfiles", "--specs=nano.specs",
                "--specs=nosys.specs", "-Wl,--gc-sections", "-T", script, ROOT / "gcc/startup.S",
                *sources, "-lm", "-o", elf, cwd=build)
            run("arm-none-eabi-objcopy", "-O", "binary", elf, binary)
            images[target] = binary.read_bytes()
        pack_images(images["boot"], images["app"], out)


if __name__ == "__main__":
    main()
