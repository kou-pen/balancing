#!/usr/bin/env python3
"""USB単体U7試験のELFを生成する。書き込みは行わない。"""
from pathlib import Path
import shutil
import subprocess

root = Path(__file__).resolve().parents[2]
project = root / "firmware/f303/balancing_f303"
drivers = project / "Drivers"
out = root / "build/f303-u7-bench"
out.mkdir(parents=True, exist_ok=True)
gcc = shutil.which("arm-none-eabi-gcc")
if not gcc:
    raise SystemExit("arm-none-eabi-gcc not found")
flags = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
         "-DSTM32F303xC", "-ffunction-sections", "-fdata-sections", "-Og", "-g3",
         "-I", str(drivers / "CMSIS/Include"),
         "-I", str(drivers / "CMSIS/Device/ST/STM32F3xx/Include")]
subprocess.run([gcc, *flags, "--specs=nano.specs", "--specs=nosys.specs",
                "-T", str(project / "STM32F303CBTX_FLASH.ld"), "-Wl,--gc-sections",
                "-Wl,--no-undefined", "-Wl,-Map=" + str(out / "firmware.map"),
                str(Path(__file__).with_name("u7_bench.c")),
                str(project / "Core/Src/system_stm32f3xx.c"),
                str(project / "Core/Startup/startup_stm32f303cbtx.s"),
                "-o", str(out / "f303_u7_usb_only_DO_NOT_FLASH.elf")], check=True)
print("PASS USB-only U7 bench build")
