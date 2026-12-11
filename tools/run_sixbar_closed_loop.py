"""固定脚長のCAD候補プラントと既存F446制御器をホストで閉ループ接続する。"""
import argparse
from gain_schedule import calculate_schedule
from physical_candidate import derive
from linear_sim import design_lqr, parse_lqr_case
from build_sixbar_integration_bench import f
from build_sixbar_bench import ROOT, BUILD, run

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ubsan",action="store_true")
    parser.add_argument("--cycle",action="store_true",help="StateEstimator・ControlCycleの数学検証")
    parser.add_argument("--fixed-motion",action="store_true",help="固定K_300による前後走行・停止の数学検証")
    parser.add_argument("--tuned-motion",action="store_true",help="Q/R探索選定候補によるホスト走行検証")
    args=parser.parse_args()
    if args.tuned_motion: args.fixed_motion=True
    if args.fixed_motion: args.cycle=True
    # 共通テーブル生成・既存の単体試験を先に実施。
    run(["python3",ROOT/"tools/build_sixbar_integration_bench.py"])
    report=calculate_schedule({})
    if report["recommended"]!="linear_delta" or report["physical_verified"]:
        raise RuntimeError("未認定候補の前提が変化")
    cases=[]
    for length in (.25,.30,.35):
        _,model,info=derive({"length":length})
        case=parse_lqr_case(model,allow_physical_candidate=True)
        d=design_lqr(case)
        # プラントはdoubleを保ち、C++側の制御器だけfloat32で評価。
        def arr(matrix):
            return "{"+",".join("{"+",".join(float(v).hex() for v in row)+"}" for row in matrix)+"}"
        cases.append("{"+",".join([f(length),float(case.equilibrium_state[0]).hex(),
                                  arr(d.a),arr(d.b),f(info["total_mass"]*9.80665/2)])+"}")
    (BUILD/"sixbar_closed_loop_cases.inc").write_text("constexpr Plant cases[]={"+",\n".join(cases)+"};\n")
    # 実装相当のfloat32固定ゲイン。走行試験では脚長別のゲインを使わない。
    _,model,_=derive({"length":.3})
    nominal=parse_lqr_case(model,allow_physical_candidate=True)
    fixed=design_lqr(nominal)
    gain=fixed.gain
    if args.tuned_motion:
        from tune_fixed_gain import tune
        tuning=tune()
        if tuning["selected"] is None or tuning["physical_verified"]:
            raise RuntimeError("未認定の改善候補なし")
        gain=tuning["selected_gain"]
        print("TUNED SIL weights",tuning["candidates"][tuning["selected"]]["weights"],flush=True)
    (BUILD/"sixbar_fixed_gain.inc").write_text("constexpr float fixedGain[13]={"+",".join(f(v) for v in (*gain[0],*gain[1],nominal.equilibrium_state[0]))+"};\n")
    app=ROOT/"firmware/f446/balancing_f446/App"
    exe=BUILD/(("cycle" if args.cycle else "closed_loop")+("_ubsan" if args.ubsan else "_host"))
    flags=["-fsanitize=undefined","-fno-sanitize-recover=all"] if args.ubsan else []
    extra=[]
    test=ROOT/"tests/test_sixbar_closed_loop.cpp"
    if args.cycle:
        extra=[app/"Src/balancing"/name for name in (
                   "control/estimator/StateEstimator.cpp","control/estimator/WheelOdometry.cpp",
                   "app/ControlCycle.cpp","app/RobotSequence.cpp","device/C620Motor.cpp")]
        test=ROOT/"tests/test_sixbar_control_cycle.cpp"
    run(["g++","-std=c++17","-O2","-ffp-contract=off","-Wall","-Wextra","-Werror",*flags,
         "-I",BUILD,"-I",ROOT/"tools","-I",app/"Inc",
         ROOT/"tools/sixbar_bench.cpp",ROOT/"tools/sixbar_integration_bench.cpp",
         app/"Src/balancing/control/estimator/LegKinematics.cpp",
         app/"Src/balancing/control/controller/BalanceControl.cpp",
         app/"Src/balancing/control/controller/MotorCommand.cpp",
         *extra,test,"-o",exe])
    run([exe,*(["--tuned-motion"] if args.tuned_motion else ["--fixed-motion"] if args.fixed_motion else [])])
if __name__=="__main__":main()
