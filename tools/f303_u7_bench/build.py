#!/usr/bin/env python3
"""USB単体U7試験のELFを生成する。書き込みは行わない。"""
from pathlib import Path
import shutil
import subprocess
import sys

root = Path(__file__).resolve().parents[2]
project = root / "firmware/f303/balancing_f303"
drivers = project / "Drivers"
variant = sys.argv[1] if len(sys.argv) > 1 else "u7_bench"
if variant not in ("u7_bench", "u7_and_test", "led_blink", "gpio_check", "gpio_ctl", "gpio_ctl_short", "gpio_ctl_5s", "gpio_ctl_adc", "gpio_ctl_estop", "gpio_ctl_rise"):
    raise SystemExit("unknown variant")
out = root / ("build/f303-u7-bench" if variant == "u7_bench" else "build/f303-u7-and-test" if variant == "u7_and_test" else "build/f303-led-blink" if variant == "led_blink" else "build/f303-gpio-check" if variant == "gpio_check" else "build/f303-gpio-ctl" if variant == "gpio_ctl" else "build/f303-gpio-ctl-short" if variant == "gpio_ctl_short" else "build/f303-gpio-ctl-5s" if variant == "gpio_ctl_5s" else "build/f303-gpio-ctl-adc" if variant == "gpio_ctl_adc" else "build/f303-gpio-ctl-estop" if variant == "gpio_ctl_estop" else "build/f303-gpio-ctl-rise")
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
                str(Path(__file__).with_name(variant + ".c")),
                str(project / "Core/Src/system_stm32f3xx.c"),
                str(project / "Core/Startup/startup_stm32f303cbtx.s"),
                "-o", str(out / ("f303_u7_usb_only_DO_NOT_FLASH.elf" if variant == "u7_bench" else ("f303_u7_and_test_DO_NOT_FLASH.elf" if variant == "u7_and_test" else ("f303_led_blink_DO_NOT_FLASH.elf" if variant == "led_blink" else ("f303_gpio_check_DO_NOT_FLASH.elf" if variant == "gpio_check" else ("f303_gpio_ctl_DO_NOT_FLASH.elf" if variant == "gpio_ctl" else ("f303_gpio_ctl_short_DO_NOT_FLASH.elf" if variant == "gpio_ctl_short" else ("f303_gpio_ctl_5s_DO_NOT_FLASH.elf" if variant == "gpio_ctl_5s" else ("f303_gpio_ctl_adc_DO_NOT_FLASH.elf" if variant == "gpio_ctl_adc" else ("f303_gpio_ctl_estop_DO_NOT_FLASH.elf" if variant == "gpio_ctl_estop" else "f303_gpio_ctl_rise_DO_NOT_FLASH.elf"))))))))))], check=True)
print("PASS USB-only U7 bench build")
