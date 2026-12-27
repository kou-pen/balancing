#!/usr/bin/env python3
"""F303 Cube生成プロジェクトをARMクロスビルド。書き込み・通電・実CAN操作なし。"""
from pathlib import Path
import argparse
import re
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT / "firmware/f303/balancing_f303"
SHARED = ROOT / "firmware/f446/balancing_f446/App"
CODECS = ("PowerBoardCodec.cpp", "ProtocolId.cpp", "ProtocolPayload.cpp")


def verify_metadata():
    ioc = (PROJECT / "balancing_f303.ioc").read_text()
    values = dict(line.split("=", 1) for line in ioc.splitlines() if "=" in line)
    expected = {
        "Mcu.CPN": "STM32F303CBT6", "RCC.HSE_VALUE": "16000000",
        "RCC.SYSCLKFreq_VALUE": "72000000", "RCC.APB1Freq_Value": "36000000",
        "RCC.ADC12outputFreq_Value": "36000000", "CAN.CalculateBaudRate": "1000000",
        "CAN.AutoBusOff": "ENABLE", "CAN.AutoRetransmission": "ENABLE",
        "TIM2.Prescaler": "71", "TIM2.Period": "999",
        "TIM2.TIM_MasterOutputTrigger": "TIM_TRGO_UPDATE", "ADC1.NbrOfConversion": "3",
        "ADC1.ExternalTrigConv": "ADC_EXTERNALTRIGCONV_T2_TRGO",
        "ADC1.DMAContinuousRequests": "ENABLE", "Dma.ADC1.0.Mode": "DMA_CIRCULAR",
        "PB5.Signal": "GPIO_Output", "PB6.Signal": "GPIO_Output", "PB9.Signal": "GPIO_Input",
        "PB3.GPIO_ModeDefaultEXTI": "GPIO_MODE_IT_FALLING",
        "PB4.GPIO_ModeDefaultEXTI": "GPIO_MODE_IT_FALLING",
        "PB7.GPIO_ModeDefaultEXTI": "GPIO_MODE_IT_FALLING",
        "ProjectManager.KeepUserCode": "true",
    }
    for key, value in expected.items():
        assert values.get(key) == value, (key, values.get(key), value)
    assert "ADC2" not in [v for k, v in values.items() if re.fullmatch(r"Mcu.IP\d+", k)]
    for irq in ("ADC1_2", "EXTI3", "EXTI4", "EXTI9_5", "USB_LP_CAN_RX0",
                "CAN_SCE", "TIM2", "DMA1_Channel1"):
        assert values["NVIC." + irq + "_IRQn"].startswith("true")
    # TX終端の唯一の所有者はF303CanPort。TME IRQを再生成で復活させない。
    assert values["NVIC.USB_HP_CAN_TX_IRQn"].startswith("false")
    msp = (PROJECT / "Core/Src/stm32f3xx_hal_msp.c").read_text()
    assert "HAL_NVIC_EnableIRQ(USB_HP_CAN_TX_IRQn)" not in msp
    meta = ET.parse(PROJECT / ".cproject")
    configs = meta.findall(".//cconfiguration//configuration")
    assert {c.get("name") for c in configs} == {"Debug", "Release"}
    for config in configs:
        mode_name = config.get("name")
        opt_suffix = ".value.og" if mode_name == "Debug" else ".value.o2"
        assert {"App", "SharedCan"} <= {e.get("name") for e in config.findall(".//sourceEntries/entry")}
        for lang in ("c", "cpp"):
            tool = next(t for t in config.findall(".//tool")
                        if t.get("superClass", "").endswith("." + lang + ".compiler"))
            opts = {o.get("value") for o in tool.findall(".//listOptionValue")}
            assert {"HSE_VALUE=16000000U", "../App/Inc",
                    "../../../f446/balancing_f446/App/Inc",
                    "-fno-math-errno", "-fsingle-precision-constant"} <= opts
            if mode_name == "Release":
                assert "NDEBUG" in opts
            assert any(o.get("superClass", "").endswith(".optimization.level") and
                       o.get("value", "").endswith(opt_suffix) for o in tool.findall("option"))
            if lang == "cpp":
                assert "-Wdouble-promotion" in opts
                assert any(o.get("value", "").endswith(".value.gnupp17") for o in tool.findall("option"))
                assert any(o.get("superClass", "").endswith(".option.noexceptions") and
                           o.get("value") == "true" for o in tool.findall("option"))
                assert any(o.get("superClass", "").endswith(".option.nortti") and
                           o.get("value") == "true" for o in tool.findall("option"))
    links = ET.parse(PROJECT / ".project").findall(".//linkedResources/link")
    assert {l.findtext("name") for l in links} == {"SharedCan", *("SharedCan/" + c for c in CODECS)}
    # 初期ビルドは電源GPIOのOFFのみ適用し、CANを開始しない。
    main = (PROJECT / "Core/Src/main.c").read_text()
    assert "hcan.Init.AutoBusOff = ENABLE;" in main
    assert "hcan.Init.AutoRetransmission = ENABLE;" in main
    bridge = (PROJECT / "App/Src/balancing/power/F303InputBridge.cpp").read_text()
    assert "balancing_f303_start(&hadc1, &htim2, &hcan)" in main
    assert "balancing_f303_poll();" in main
    assert "runF303CanCycle(*application, canPort, input, result," in bridge
    assert "applyBoard, canCommitAllowed, forceOff, &applied,\n        requestedStop);" in bridge
    startup = (PROJECT / "App/Src/balancing/power/F303Startup.cpp").read_text()
    assert "startF303Runtime(productionConfig,adc,timer,can)" in bridge
    assert "startF303Peripherals(config" in bridge
    assert "if (config.canEnabled)" in startup and "port.start(config.txDeadlineMs)" in startup
    for name in ("HAL_CAN_Start(", "HAL_CAN_AddTxMessage(", "HAL_IWDG_Init("):
        assert name not in main and name not in bridge
    assert main.index("balancing_f303_capture_reset_flags();") < main.index("HAL_Init();")
    assert "constexpr balancing::power::F303RuntimeConfig productionConfig{}" in bridge
    assert "watchdog.refreshAfterCycle(result.cycle, input.nowUs, completionStillValid, &applied)" in bridge
    config = (PROJECT / "App/Inc/balancing/power/F303Startup.hpp").read_text()
    for default in ("ApplicationConfig application{}", "bool canEnabled{}", "std::uint32_t txDeadlineMs{}", "F303WatchdogConfig watchdog{}"):
        assert default in config
    assert "IWDG" not in [v for k, v in values.items() if re.fullmatch(r"Mcu.IP\d+", k)]
    assert "MX_IWDG_Init(" not in main
    gpio = (PROJECT / "App/Src/balancing/power/F303BoardGpio.cpp").read_text()
    assert "std::optional<Application> application;" in bridge
    assert "appConfig.resetCause = watchdog.resetCause(config.batteryResetFlags);" in bridge
    assert "application.emplace(appConfig);" in bridge
    assert "std::optional<std::uint32_t> batteryResetFlags{}" in config
    assert "mainConfirmed" not in bridge
    assert "GPIOB->BRR = enables;" in gpio
    assert "HAL_GPIO_WritePin(GPIOB, enables, GPIO_PIN_SET)" not in gpio
    assert "F303BoardGpio boardGpio{}" in bridge
    assert "boardGpio.configureOutputs(config.application.powerPinsVerified)" in bridge
    assert "activeOutputsVerified_ && allowed" in gpio
    assert "GPIOB->BSRR = requested" in gpio
    assert main.index("HAL_GPIO_WritePin(GPIOB, MCU_PRECHARGE_EN_Pin|MCU_MAIN_EN_Pin, GPIO_PIN_RESET)") < main.index("GPIO_InitStruct.Pin = MCU_PRECHARGE_EN_Pin|MCU_MAIN_EN_Pin;")
    # 例外経路は通常制御やHALの状態に依存せず、待機前に両ENを落とす。
    irq = (PROJECT / "Core/Src/stm32f3xx_it.c").read_text()
    for name in ("NMI", "HardFault", "MemManage", "BusFault", "UsageFault"):
        body = irq.split("void " + name + "_Handler(void)", 1)[1].split("while (1)", 1)[0]
        assert "exception_power_off();" in body, name
    assert "GPIOB->BRR = (uint32_t)(MCU_PRECHARGE_EN_Pin | MCU_MAIN_EN_Pin);" in irq
    assert "__HAL_RCC_GPIOB_IS_CLK_ENABLED()" in irq
    assert "GPIOA->BRR = LED_STATUS_Pin;" in irq
    assert "__HAL_RCC_GPIOA_IS_CLK_ENABLED()" in irq
    print("PASS generated .ioc / C++ metadata / OFF-only GPIO boundary / exception handlers", flush=True)


def build(mode, toolchain, logic_deadline=None):
    out = ROOT / "build/f303-cube-project" / mode
    out.mkdir(parents=True, exist_ok=True)
    elf = out / ("balancing_f303_logic_bench_DO_NOT_FLASH.elf" if mode == "LogicBench"
                 else "balancing_f303_power_bench_DO_NOT_FLASH.elf" if mode == "PowerBench"
                 else "balancing_f303_DO_NOT_FLASH.elf")
    elf.unlink(missing_ok=True)
    gcc, gxx = (toolchain / ("arm-none-eabi-" + name) for name in ("gcc", "g++"))
    drivers = PROJECT / "Drivers"
    cpu = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"]
    flags = cpu + ["-DUSE_HAL_DRIVER", "-DSTM32F303xC", "-DHSE_VALUE=16000000U",
                   "-ffunction-sections", "-fdata-sections",
                   "-fno-math-errno", "-fsingle-precision-constant",
                   "-g3" if mode != "Release" else "-g0",
                   "-Og" if mode != "Release" else "-O2"]
    if mode == "LogicBench":
        assert logic_deadline is not None and 2 <= logic_deadline < 0x80000000
        flags += ["-DBALANCING_F303_LOGIC_BENCH",
                  f"-DBALANCING_F303_LOGIC_TX_DEADLINE_MS={logic_deadline}"]
    if mode == "PowerBench":
        flags += ["-DBALANCING_F303_POWER_BENCH", "-DNDEBUG"]
    if mode == "Release":
        flags.append("-DNDEBUG")
    for directory in (PROJECT / "Core/Inc", PROJECT / "App/Inc", SHARED / "Inc",
                      drivers / "STM32F3xx_HAL_Driver/Inc",
                      drivers / "STM32F3xx_HAL_Driver/Inc/Legacy",
                      drivers / "CMSIS/Include", drivers / "CMSIS/Device/ST/STM32F3xx/Include"):
        flags += ["-I", str(directory)]
    sources = sorted((PROJECT / "Core").rglob("*.c"))
    sources += sorted((drivers / "STM32F3xx_HAL_Driver/Src").glob("*.c"))
    sources += sorted((PROJECT / "App/Src").rglob("*.cpp"))
    sources += [SHARED / "Src/balancing/communication/can" / name for name in CODECS]
    sources += sorted((PROJECT / "Core/Startup").glob("*.s"))
    assert any(s.name.startswith("startup_") for s in sources)
    objs = []
    for index, src in enumerate(sources):
        obj = out / f"{index:02d}_{src.stem}.o"
        cpp = src.suffix == ".cpp"
        extra = ["-std=gnu++17", "-fno-exceptions", "-fno-rtti", "-Wdouble-promotion",
                 "-Wall", "-Wextra", "-Werror"] if cpp else (
            ["-std=gnu11"] if src.suffix == ".c" else ["-x", "assembler-with-cpp"])
        subprocess.run([str(gxx if cpp else gcc), *flags, *extra, "-c", str(src), "-o", str(obj)], check=True)
        objs.append(str(obj))
        print(f"PASS {mode} compile {src.name}", flush=True)
    subprocess.run([str(gxx), *cpu, "--specs=nano.specs", "--specs=nosys.specs", "-static",
                    "-T", str(PROJECT / "STM32F303CBTX_FLASH.ld"), "-Wl,--gc-sections",
                    "-Wl,--no-undefined", "-Wl,-Map=" + str(out / "firmware.map"), *objs,
                    "-Wl,--start-group", "-lc", "-lm", "-lstdc++", "-lsupc++", "-Wl,--end-group",
                    "-o", str(elf)], check=True)
    symbols = subprocess.check_output([str(toolchain / "arm-none-eabi-nm"), "-C", str(elf)], text=True)
    for name in ("balancing_f303_start", "balancing_f303_poll", "Application::runCycle",
                 "PowerCan::step", "PowerMonitor::evaluate", "PowerController::step",
                 "BoardIO::evaluate", "TIM2_IRQHandler", "DMA1_Channel1_IRQHandler", "ADC1_2_IRQHandler",
                 "EXTI3_IRQHandler", "EXTI4_IRQHandler", "EXTI9_5_IRQHandler",
                 "USB_LP_CAN_RX0_IRQHandler", "CAN_SCE_IRQHandler",
                 "HAL_ADC_ConvHalfCpltCallback", "HAL_ADC_ConvCpltCallback",
                 "runF303CanCycle", "F303CanPort::configure", "F303CanPort::capture",
                 "HAL_CAN_RxFifo0MsgPendingCallback", "HAL_CAN_ErrorCallback",
                 "balancing_f303_capture_reset_flags", "F303Watchdog::start",
                 "F303Watchdog::refreshAfterCycle", "HAL_IWDG_Init", "HAL_IWDG_Refresh",
                 "F303BoardGpio::takeInputs", "F303BoardGpio::apply", "HAL_GPIO_EXTI_Callback",
                 "startF303Peripherals", "F303BoardGpio::matchesApplied"):
        assert name in symbols, name
    assert not re.search(r"^[0-9a-fA-F]+ T USB_HP_CAN_TX_IRQHandler$", symbols, re.M)
    vector = out / "vector.bin"
    subprocess.run([str(toolchain / "arm-none-eabi-objcopy"), "-O", "binary",
                    "-j", ".isr_vector", str(elf), str(vector)], check=True)
    vectors = vector.read_bytes()
    # ADC1_2_IRQn=18。weak Default_Handlerへの結合では合格させない。
    adc_irq = re.search(r"^([0-9a-fA-F]+) T ADC1_2_IRQHandler$", symbols, re.M)
    assert adc_irq, "ADC1_2_IRQHandler must be strong"
    assert struct.unpack_from("<I", vectors, (16+18)*4)[0] == (int(adc_irq.group(1),16)|1)
    # CPU例外ベクタも強い実装を指していることを検査。
    for index, name in enumerate(("NMI", "HardFault", "MemManage", "BusFault", "UsageFault"), 2):
        handler = re.search(r"^([0-9a-fA-F]+) T " + name + r"_Handler$", symbols, re.M)
        assert handler and struct.unpack_from("<I", vectors, index*4)[0] == (int(handler.group(1),16)|1), name
    sp, reset = struct.unpack_from("<II", vectors)
    assert sp == 0x20008000 and 0x08000000 <= reset < 0x08020000 and reset & 1
    subprocess.run([str(toolchain / "arm-none-eabi-size"), str(elf)], check=True)
    print(f"PASS {mode} ARM project link and vectors; DO NOT FLASH", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--configuration", choices=("Debug", "Release", "LogicBench", "PowerBench"), action="append")
    parser.add_argument("--logic-tx-deadline-ms", type=int,
                        help="explicit isolated logic-bench TX deadline, not a production setting")
    parser.add_argument("--toolchain", type=Path)
    args = parser.parse_args()
    modes = args.configuration or ["Debug", "Release"]
    if "LogicBench" in modes:
        if args.logic_tx_deadline_ms is None or not 2 <= args.logic_tx_deadline_ms < 0x80000000:
            parser.error("LogicBench requires an explicit TX deadline (2..2147483647 ms)")
    elif args.logic_tx_deadline_ms is not None:
        parser.error("logic deadline requires LogicBench")
    verify_metadata()
    compiler = shutil.which("arm-none-eabi-g++")
    toolchain = args.toolchain or (Path(compiler).parent if compiler else
                                 next(Path("/opt/st").rglob("arm-none-eabi-g++")).parent)
    for mode in modes:
        build(mode, toolchain, args.logic_tx_deadline_ms)


if __name__ == "__main__":
    main()
