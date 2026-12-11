"""オフラインC++候補の表生成・ホスト/ARMオブジェクトビルド。書込みなし。"""
import argparse
import math
from pathlib import Path
import shutil
import struct
import subprocess

ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/"build/sixbar-bench"

def run(argv):
    print("+", " ".join(map(str,argv)),flush=True)
    subprocess.run(list(map(str,argv)),check=True)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm",action="store_true")
    parser.add_argument("--ubsan",action="store_true")
    args=parser.parse_args()
    BUILD.mkdir(parents=True,exist_ok=True)
    # IEEE binary32へ一度丸め、正確な16進floatリテラルを出力。起動時sin計算なし。
    values=[struct.unpack("f",struct.pack("f",math.sin(i*math.pi/1800)))[0] for i in range(901)]
    (BUILD/"sixbar_sin_table.inc").write_text("\n".join(v.hex()+"f," for v in values)+"\n")
    source=ROOT/"tools/sixbar_bench.cpp"
    common=["-std=c++17","-O2","-ffp-contract=off","-Wall","-Wextra","-Werror","-I",BUILD,"-I",ROOT/"tools"]
    if args.arm:
        compiler=shutil.which("arm-none-eabi-g++")
        if not compiler: raise RuntimeError("ARM toolchain not found")
        obj=BUILD/"sixbar_arm.o"
        run([compiler,*common,"-mcpu=cortex-m4","-mthumb","-mfpu=fpv4-sp-d16","-mfloat-abi=hard","-ffunction-sections","-fdata-sections","-fstack-usage","-c",source,"-o",obj])
        bin_dir=Path(compiler).parent
        run([bin_dir/"arm-none-eabi-size","-A",obj])
        run([bin_dir/"arm-none-eabi-nm","-S","-C",obj])
    else:
        exe=BUILD/("sixbar_ubsan" if args.ubsan else "sixbar_host")
        flags=["-fsanitize=undefined","-fno-sanitize-recover=all"] if args.ubsan else []
        run(["g++",*common,*flags,source,ROOT/"tests/test_sixbar_bench.cpp","-o",exe])
        run([exe])

if __name__=="__main__": main()
