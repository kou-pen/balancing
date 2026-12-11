"""非駆動DWT計測候補を独立ELFとしてリンク検査する。実機書込機能なし。"""
import shutil
import subprocess
import struct
from pathlib import Path
from build_sixbar_bench import ROOT, BUILD, run

def main():
    run(["python3",ROOT/"tools/build_sixbar_integration_bench.py","--arm"])
    cc=shutil.which("arm-none-eabi-g++")
    if not cc: raise RuntimeError("ARM toolchain not found")
    bin_dir=Path(cc).parent
    gcc=bin_dir/"arm-none-eabi-gcc"
    fw=ROOT/"firmware/f446/balancing_f446"
    out=BUILD/"timing-probe"
    out.mkdir(parents=True,exist_ok=True)
    elf=out/"f446_math_timing_DO_NOT_FLASH.elf"
    elf.unlink(missing_ok=True)
    cpu=["-mcpu=cortex-m4","-mthumb","-mfpu=fpv4-sp-d16","-mfloat-abi=hard"]
    common=cpu+["-O2","-ffp-contract=off","-ffunction-sections","-fdata-sections","-DSTM32F446xx"]
    for d in (BUILD,ROOT/"tools",fw/"App/Inc",fw/"Drivers/CMSIS/Include",fw/"Drivers/CMSIS/Device/ST/STM32F4xx/Include"):
        common+=["-I",d]
    sources=[fw/"Core/Startup/startup_stm32f446retx.s",fw/"Core/Src/system_stm32f4xx.c",
             fw/"App/Src/balancing/control/estimator/LegKinematics.cpp",
             fw/"App/Src/balancing/control/controller/BalanceControl.cpp",
             fw/"App/Src/balancing/control/controller/MotorCommand.cpp",
             ROOT/"tests/f446_math_timing_probe.cpp"]
    objects=[BUILD/"sixbar_bench_arm.o",BUILD/"sixbar_integration_bench_arm.o"]
    for source in sources:
        obj=out/(source.stem+".o")
        cpp=source.suffix==".cpp"
        flags=["-std=c++17","-fno-exceptions","-fno-rtti","-Wall","-Wextra","-Werror"] if cpp else []
        run([cc if cpp else gcc,*common,*flags,"-c",source,"-o",obj])
        objects.append(obj)
    # 既存F303リンク検証用レイアウトをF446容量に合わせてbuild内で生成。
    # 製品のリンカ・Core/Driversは変更しない。
    ld=out/"probe.ld"
    ld.write_text((ROOT/"tests/f303_arm_link_probe.ld").read_text()
                  .replace("F303CB","F446RE").replace("128 KiB Flash / 32 KiB通常SRAM","512 KiB Flash / 128 KiB SRAM")
                  .replace("startup_stm32f303xc.s","startup_stm32f446retx.s")
                  .replace("LENGTH = 128K","LENGTH = 512K").replace("LENGTH = 32K","LENGTH = 128K")
                  .replace("_estack - 2048","_estack - 8192"))
    run([cc,*cpu,"-nostartfiles","--specs=nano.specs","--specs=nosys.specs","-T",ld,
         "-Wl,--gc-sections","-Wl,--no-undefined","-Wl,-Map="+str(out/"probe.map"),*objects,"-o",elf])
    nm=subprocess.check_output([str(bin_dir/"arm-none-eabi-nm"),"-C",str(elf)],text=True)
    for symbol in ("Reset_Handler","probe_result","sixbar_bench::measureCycles","sixbar_bench::schedule","sixbar_bench::springAssist","BalanceControl::compute","MotorCommand::evaluate"):
        if symbol not in nm: raise RuntimeError("missing "+symbol)
    for symbol in ("HAL_CAN","HAL_GPIO","MotorService::","CanPort::","RobotSequence::","StateEstimator::update"):
        if symbol in nm: raise RuntimeError("unexpected linked hardware or state path "+symbol)
    vec=out/"vector.bin"
    run([bin_dir/"arm-none-eabi-objcopy","-O","binary","-j",".isr_vector",elf,vec])
    sp,reset=struct.unpack_from("<II",vec.read_bytes())
    if sp!=0x20020000 or not reset&1 or not 0x08000000<=reset<0x08080000:
        raise RuntimeError("invalid vector")
    run([bin_dir/"arm-none-eabi-size",elf])
    print(f"PASS non-driving link probe: SP={sp:#x}, reset={reset:#x}; DO NOT FLASH")

if __name__=="__main__": main()
