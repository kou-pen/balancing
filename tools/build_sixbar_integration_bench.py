"""既定のWeb候補を再計算し、独立C++検証用の表と参照値を生成する。"""
import argparse
import math
import struct
import shutil
from pathlib import Path
import subprocess
from gain_schedule import calculate_schedule, evaluate
from sixbar_candidate import spring_length_and_derivative
from physical_candidate import DEFAULTS
from build_sixbar_bench import ROOT, BUILD, run

def f(v):
    return struct.unpack("f",struct.pack("f",float(v)))[0].hex()+"f"

def rows(a):
    return "{\n"+",\n".join("{"+",".join(map(f,row))+"}" for row in a)+"\n}"

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm",action="store_true")
    parser.add_argument("--ubsan",action="store_true")
    args=parser.parse_args()
    BUILD.mkdir(parents=True,exist_ok=True)
    report=calculate_schedule({})
    cand=next(c for c in report["candidates"] if c["name"]=="linear_delta")
    if not cand["accepted"] or report["physical_verified"]:
        raise RuntimeError("既定の未認定差分補間が候補条件を満たさない")
    lo,hi=cand["range_mm"]
    n=len(cand["table"])
    (BUILD/"sixbar_schedule_table.inc").write_text(
        f"constexpr unsigned intervals={n};\nconstexpr float min_mm={f(lo)},max_mm={f(hi)},inv_step_mm={f(cand['inv_step_mm'])};\n"+
        "constexpr float base[intervals][13]="+rows(cand["table"])+";\nconstexpr float delta[intervals][13]="+rows(cand["delta"])+";\n")
    (BUILD/"sixbar_sin_table.inc").write_text("\n".join(f(math.sin(i*math.pi/1800))+"," for i in range(901))+"\n")
    refs=[]
    for length in report["validation_lengths_mm"]:
        ell,der=spring_length_and_derivative(length/1000)
        p=DEFAULTS
        force=p["spring_force"]*(1+p["spring_progression"]*(p["spring_max_length"]-ell)/p["spring_stroke"])
        refs.append([length,*evaluate(cand,length),ell,force,force*der])
    (BUILD/"sixbar_integration_refs.inc").write_text("constexpr float refs[][17]="+rows(refs)+";\n")
    common=["-std=c++17","-O2","-ffp-contract=off","-Wall","-Wextra","-Werror","-I",BUILD,"-I",ROOT/"tools"]
    sources=[ROOT/"tools/sixbar_bench.cpp",ROOT/"tools/sixbar_integration_bench.cpp"]
    if args.arm:
        cc=shutil.which("arm-none-eabi-g++")
        if not cc: raise RuntimeError("ARM toolchain not found")
        for source in sources:
            obj=BUILD/(source.stem+"_arm.o")
            run([cc,*common,"-mcpu=cortex-m4","-mthumb","-mfpu=fpv4-sp-d16","-mfloat-abi=hard","-ffunction-sections","-fdata-sections","-fstack-usage","-c",source,"-o",obj])
            run([Path(cc).parent/"arm-none-eabi-size","-A",obj])
            run([Path(cc).parent/"arm-none-eabi-nm","-S","-C",obj])
    else:
        exe=BUILD/("integration_ubsan" if args.ubsan else "integration_host")
        flags=["-fsanitize=undefined","-fno-sanitize-recover=all"] if args.ubsan else []
        run(["g++",*common,*flags,*sources,ROOT/"tests/test_sixbar_integration_bench.cpp","-o",exe])
        run([exe])

if __name__=="__main__": main()
