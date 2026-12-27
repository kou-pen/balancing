#!/usr/bin/env python3
"""実機非依存の制御コアをホスト環境でビルド・試験する。"""

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build" / "host"
F446_APP = ROOT / "firmware" / "f446" / "balancing_f446" / "App"
OUT.mkdir(parents=True, exist_ok=True)

balance_controller = F446_APP / "Src/balancing/control/controller/BalanceControl.cpp"
balance_geometry = F446_APP / "Src/balancing/control/estimator/LegKinematics.cpp"

common = [
    "g++",
    "-std=c++17",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-pedantic",
    "-I",
    str(F446_APP / "Inc"),
    str(balance_controller), str(balance_geometry),
    str(ROOT / "tests" / "test_core.cpp"),
    "-lm",
]
for label, flags in [
    ("通常ビルド", []),
    ("未定義動作検査", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / ("test_core_ubsan" if flags else "test_core")
    command = common + flags + ["-o", str(path)]
    print(f"[{label}] コンパイル", flush=True)
    subprocess.run(command, check=True, cwd=ROOT, timeout=30)
    print(f"[{label}] 実行", flush=True)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

motor_codec_sources = [
    str(F446_APP / "Src/balancing/communication/Rs06Codec.cpp"),
    str(F446_APP / "Src/balancing/communication/C620Codec.cpp"),
]
motor_common = ["g++","-std=c++17","-Wall","-Wextra","-Werror","-pedantic",
    "-I",str(F446_APP / "Inc"), *motor_codec_sources,
    str(ROOT / "tests/test_motor_can.cpp"), "-lm"]
for label, flags in [
    ("CAN通常ビルド", []),
    ("CAN未定義動作検査", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / ("test_motor_can_ubsan" if flags else "test_motor_can")
    print(f"[{label}] コンパイル", flush=True)
    subprocess.run(motor_common + flags + ["-o", str(path)], check=True, cwd=ROOT, timeout=30)
    print(f"[{label}] 実行", flush=True)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# Both Application tests link the same C++ control cycle and mathematics.
app_source = F446_APP / "Src" / "balancing"
app_math_cpp = [str(app_source / name) for name in (
    "app/ControlCycle.cpp", "app/CycleHealthMonitor.cpp", "device/UsbHostPort.cpp", "app/PowerBoardService.cpp", "app/DualSenseService.cpp", "communication/usb/DualSenseProtocol.cpp", "app/RemoteControlService.cpp", "app/DiagnosticsService.cpp", "app/StatusIndicator.cpp", "device/StatusIndicatorPort.cpp", "control/controller/MotorCommand.cpp",
    "control/controller/BalanceControl.cpp", "control/estimator/StateEstimator.cpp",
    "control/estimator/LegKinematics.cpp", "control/estimator/WheelOdometry.cpp")]
power_codec_sources = [str(app_source / ("communication/can/" + name)) for name in
                       ("PowerBoardCodec.cpp", "ProtocolPayload.cpp")]
power_id_source = str(app_source / "communication/can/ProtocolId.cpp")
remote_codec_source = str(app_source / "communication/can/RemoteControlCodec.cpp")
app_math_cpp += power_codec_sources + [remote_codec_source,
    str(app_source / "communication/can/DiagnosticsCodec.cpp"),
    str(app_source / "app/Can2ServiceLink.cpp")]
cpp_common = [
    "g++",
    "-std=c++17",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-pedantic",
    "-I",
    str(F446_APP / "Inc"),
    str(F446_APP / "Src" / "balancing" / "app" / "application.cpp"),
    str(app_source / "app" / "DriveRuntime.cpp"),
    str(app_source / "app" / "DriveExecution.cpp"),
    str(app_source / "communication/can/MotorFramePlan.cpp"),
    *motor_codec_sources,
    *[str(app_source / n) for n in ("app/MotorCanLink.cpp","app/MotorService.cpp","device/Rs06Motor.cpp","device/C620Motor.cpp")],
    str(ROOT / "tests" / "test_cpp_app.cpp"),
    "-I", str(ROOT / "tests" / "stubs_can1"),
    str(app_source / "communication/can/CanPort.cpp"),
    str(app_source / "communication/can/CanTxScheduler.cpp"),
    str(app_source / "app" / "RobotSequence.cpp"),
    *app_math_cpp, power_id_source,
]
for label, flags in [
    ("C++アプリ通常ビルド", []),
    ("C++アプリ未定義動作検査", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / ("test_cpp_app_ubsan" if flags else "test_cpp_app")
    print(f"[{label}] コンパイル", flush=True)
    subprocess.run(cpp_common + flags + ["-lm", "-o", str(path)], check=True, cwd=ROOT, timeout=30)
    print(f"[{label}] 実行", flush=True)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)
# The fixture is not the actual six-bar CAD mechanism. Test only mathematical properties.
leg_common = [
    "g++",
    "-std=c++17",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-pedantic",
    "-I",
    str(F446_APP / "Inc"),
    str(balance_geometry),
    str(ROOT / "tests" / "test_leg_kinematics.cpp"),
    "-lm",
]
for label, flags in [
    ("運動学fixture通常ビルド", []),
    ("運動学fixture未定義動作検査", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / ("test_leg_kinematics_ubsan" if flags else "test_leg_kinematics")
    print(f"[{label}] コンパイル", flush=True)
    subprocess.run(leg_common + flags + ["-o", str(path)], check=True, cwd=ROOT, timeout=30)
    print(f"[{label}] 実行", flush=True)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# USB/CAN操作元の切替、通信断→ニュートラル復旧を実際のC++入力サービスで試験。
operator_common = [
    "g++","-std=c++17","-Wall","-Wextra","-Werror","-pedantic",
    "-I",str(F446_APP / "Inc"),
    str(app_source / "app/RemoteControlService.cpp"),
    remote_codec_source, str(app_source / "communication/can/ProtocolPayload.cpp"), power_id_source,
    str(ROOT / "tests/test_operator_input.cpp"), "-lm",
]
for label, flags in [
    ("操作入力モック通常ビルド", []),
    ("操作入力モックUBSan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / ("test_operator_input_ubsan" if flags else "test_operator_input")
    print(f"[{label}] コンパイル", flush=True)
    subprocess.run(operator_common + flags + ["-o", str(path)], check=True, cwd=ROOT, timeout=30)
    print(f"[{label}] 実行", flush=True)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# BNO055 mock: 静止ジャイロ校正・取付軸変換・相補フィルタの境界を検証。
attitude_common = [
    "g++",
    "-std=c++17",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-pedantic",
    "-I",
    str(F446_APP / "Inc"),
    str(F446_APP / "Src" / "balancing" / "control" / "filter" / "ImuAttitudeSource.cpp"),
    str(ROOT / "tests" / "test_attitude_filter.cpp"),
    "-lm",
]
for label, flags in [
    ("姿勢フィルタ通常ビルド", []),
    ("姿勢フィルタUBSan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / ("test_attitude_filter_ubsan" if flags else "test_attitude_filter")
    print(f"[{label}] コンパイル", flush=True)
    subprocess.run(attitude_common + flags + ["-o", str(path)], check=True, cwd=ROOT, timeout=30)
    print(f"[{label}] 実行", flush=True)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# ARM前固定脚長目標とRoll差動をC++単体で検証。実機ゲインは使用しない。
leg_pd_common = [
    "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
    "-I", str(F446_APP / "Inc"),
    str(balance_controller), str(balance_geometry),
    str(ROOT / "tests" / "test_leg_pd.cpp"), "-lm",
]
for label, flags in [
    ("固定脚長/ロールPD通常ビルド", []),
    ("固定脚長/ロールPD UBSan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / ("test_leg_pd_ubsan" if flags else "test_leg_pd")
    print(f"[{label}] コンパイル", flush=True)
    subprocess.run(leg_pd_common + flags + ["-o", str(path)], check=True, cwd=ROOT, timeout=30)
    print(f"[{label}] 実行", flush=True)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# 車輪倒立LQR配分との境界も含むYaw PIの通常・UBSan回帰。
yaw_pi_common = [
    "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
    "-I", str(F446_APP / "Inc"),
    str(balance_controller), str(balance_geometry),
    str(ROOT / "tests" / "test_yaw_pi.cpp"), "-lm",
]
for label, flags in [
    ("Yaw PI通常ビルド", []),
    ("Yaw PI UBSan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / ("test_yaw_pi_ubsan" if flags else "test_yaw_pi")
    print(f"[{label}] コンパイル", flush=True)
    subprocess.run(yaw_pi_common + flags + ["-o", str(path)], check=True, cwd=ROOT, timeout=30)
    print(f"[{label}] 実行", flush=True)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# 仮想時計でARMとFAULTの境界を検証する。実機のCANやモータは使用しない。
robot_sequence_common = [
    "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
    "-I", str(F446_APP / "Inc"),
    str(F446_APP / "Src" / "balancing" / "app" / "RobotSequence.cpp"),
    str(ROOT / "tests" / "test_robot_sequence.cpp"),
]
for label, flags in [
    ("RobotSequence 通常ビルド", []),
    ("RobotSequence UBSan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / ("test_robot_sequence_ubsan" if flags else "test_robot_sequence")
    print(f"[{label}] コンパイル", flush=True)
    subprocess.run(robot_sequence_common + flags + ["-o", str(path)],
                   check=True, cwd=ROOT, timeout=30)
    print(f"[{label}] 実行", flush=True)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# C++モータcodecを共通利用する4軸ハンドシェイク。
rs06_source = F446_APP / "Src/balancing"
rs06_service_sources = [
    str(rs06_source / "app" / "RobotSequence.cpp"),
    str(rs06_source / "app" / "MotorService.cpp"),
    str(rs06_source / "device" / "Rs06Motor.cpp"),
    str(rs06_source / "device" / "C620Motor.cpp"),
    *motor_codec_sources,
]
rs06_service_common = [
    "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
    "-I", str(F446_APP / "Inc"),
] + rs06_service_sources
can1_sources = [
    "-I", str(ROOT / "tests" / "stubs_can1"),
    str(rs06_source / "communication" / "can" / "CanPort.cpp"),
]
for suffix, flags in [
    ("", []),
    ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    for test, extra_sources in (("test_motor_service_rs06", []),
                                ("test_f446_can_port", can1_sources)):
        path = OUT / f"{test}{suffix}"
        print(f"[{test}{suffix}] コンパイル", flush=True)
        source = ROOT / "tests" / f"{test}.cpp"
        subprocess.run(rs06_service_common + extra_sources + flags +
                       [str(source), "-lm", "-o", str(path)],
                       check=True, cwd=ROOT, timeout=30)
        subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

can_dispatch_common = [
    "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
    "-I", str(ROOT / "tests" / "stubs_can1"), "-I", str(F446_APP / "Inc"),
    str(rs06_source / "communication" / "can" / "CanPort.cpp"),
    str(rs06_source / "communication" / "can" / "CanRouter.cpp"),
    str(rs06_source / "communication" / "can" / "ProtocolId.cpp"),
    str(rs06_source / "communication" / "can" / "CanTxScheduler.cpp"),
]
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable=OUT / f"test_motor_bench{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(ROOT / "tests" / "stubs_can1"), "-I", str(F446_APP / "Inc")] + [
        str(rs06_source / "communication/can/CanPort.cpp"),
        str(rs06_source / "communication/can/CanRouter.cpp"),
        str(rs06_source / "communication/can/ProtocolId.cpp"),
        str(rs06_source / "communication/can/CanTxScheduler.cpp"),
        *motor_codec_sources,
        str(rs06_source / "device/Rs06Motor.cpp"),
        str(rs06_source / "device/C620Motor.cpp"),
        str(rs06_source / "bench/MotorBench.cpp"),
        str(ROOT / "tests/test_motor_bench.cpp"),
        "-lm",
    ] + flags + ["-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable=OUT / f"test_six_axis_bench{suffix}"
    subprocess.run(can_dispatch_common + [
        *motor_codec_sources,
        str(rs06_source / "device/Rs06Motor.cpp"),
        str(rs06_source / "device/C620Motor.cpp"),
        str(rs06_source / "app/MotorService.cpp"),
        str(rs06_source / "app/MotorCanLink.cpp"),
        str(rs06_source / "bench/SixAxisBench.cpp"),
        str(ROOT / "tests/test_six_axis_bench.cpp"),
        "-lm",
    ] + flags + ["-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable=OUT / f"test_f446_bench_runtime{suffix}"
    subprocess.run(can_dispatch_common + [
        "-DBALANCING_BENCH_BUILD",
        *motor_codec_sources,
        str(rs06_source / "device/Rs06Motor.cpp"),
        str(rs06_source / "device/C620Motor.cpp"),
        str(rs06_source / "bench/MotorBench.cpp"),
        str(rs06_source / "bench/f446_motor_bench_runtime.cpp"),
        str(rs06_source / "bench/SixAxisBench.cpp"),
        str(rs06_source / "app/MotorService.cpp"),
        str(rs06_source / "app/MotorCanLink.cpp"),
        str(rs06_source / "app/CycleHealthMonitor.cpp"),
        str(rs06_source / "device/F446Watchdog.cpp"),
        str(ROOT / "tests/test_f446_bench_runtime.cpp"),
        "-lm",
    ] + flags + ["-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    for mode in ("--rs","--wheel","--failures","--rollback","--gap","--iwdg",
                 "--operation-rs","--operation-wheel","--operation-fault","--wheel-clock-race",
                 "--six-axis","--six-axis-no-iwdg","--six-axis-failures","--six-axis-rollback",
                 "--six-axis-start-fault","--six-axis-input-boundary","--six-axis-permit-loss",
                 "--single-watchdog-start-rs","--single-watchdog-start-wheel","--single-watchdog-active-wheel",
                 "--wheel-estop-pi","--wheel-estop-f303",
                 "--rs-estop-pi","--rs-estop-f303","--rs-estop-busoff","--rs-estop-rxlost","--rs-estop-rollback",
                 "--single-permit-rs","--single-permit-rs-enable","--single-permit-wheel","--single-permit-no-iwdg","--single-permit-frozen"):
        subprocess.run([str(executable),mode], check=True, cwd=ROOT, timeout=30)

for test, extra_sources in [
    ("test_f446_can1_runtime", rs06_service_sources + app_math_cpp + [str(rs06_source / "app" / "MotorCanLink.cpp"), str(rs06_source / "device" / "f446_can1_runtime.cpp"), str(rs06_source / "device/F446Watchdog.cpp"), str(rs06_source / "communication" / "can" / "Can2FilterPlan.cpp"), str(rs06_source / "app" / "application.cpp"), str(rs06_source / "app" / "DriveExecution.cpp"), str(rs06_source / "control/filter/ImuAttitudeSource.cpp"), str(ROOT / "tests" / "sil" / "DriveRuntime.cpp"), str(rs06_source / "communication" / "can" / "MotorFramePlan.cpp")]),
    ("test_f446_can_event_poll", rs06_service_sources + app_math_cpp + [str(rs06_source / "app" / "MotorCanLink.cpp"), str(rs06_source / "communication" / "can" / "MotorFramePlan.cpp"), str(rs06_source / "control" / "filter" / "ImuAttitudeSource.cpp")]),
]:
    for suffix, flags in [
        ("", []),
        ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
    ]:
        path = OUT / f"{test}{suffix}"
        source = ROOT / "tests" / f"{test}.cpp"
        link_libraries = []
        if test in ("test_f446_can_event_poll", "test_f446_can1_runtime"):
            link_libraries = ["-lm"]
        print(f"[{test}{suffix}] コンパイル", flush=True)
        three_peer_sources = []
        if test == "test_f446_can1_runtime":
            f303_path = ROOT / "firmware/f303/balancing_f303/App"
            pi_path = ROOT / "raspberry_pi/src/balancing_can"
            three_peer_sources = ["-I", str(f303_path / "Inc"), "-I", str(pi_path / "include")] + [
                str(f303_path / ("Src/balancing/power/" + name)) for name in
                ("application.cpp","PowerController.cpp","PowerMonitor.cpp","PowerCan.cpp","BoardIO.cpp")] + [
                str(pi_path / ("src/" + name)) for name in
                ("CanPeer.cpp","PeerState.cpp","OperationGate.cpp","MotionCandidate.cpp")]
        subprocess.run(can_dispatch_common + extra_sources + three_peer_sources + flags +
                       [str(source)] + link_libraries + ["-o", str(path)],
                       check=True, cwd=ROOT, timeout=30)
        subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)
        if test == "test_f446_can1_runtime":
            # Reuse the runtime source list but never compile/link the SIL implementation.
            production=[x for x in extra_sources if "/tests/sil/" not in x]
            stop_path=OUT / f"test_f446_stop_output{suffix}"
            subprocess.run(can_dispatch_common + production +
                [str(rs06_source / "app/DriveRuntime.cpp"),str(ROOT / "tests/test_f446_stop_output.cpp")] +
                flags + ["-lm","-o",str(stop_path)],check=True,cwd=ROOT,timeout=30)
            for mode in ("default","boot-silence","collision","normal","timing","faults","retry","readiness","report","six-axis-observation","six-axis-endurance"):
                subprocess.run([str(stop_path),"--"+mode],check=True,cwd=ROOT,timeout=30)
            subprocess.run([str(path), "--rollback-failure"], check=True, cwd=ROOT, timeout=30)
            subprocess.run([str(path), "--motor-observation"], check=True, cwd=ROOT, timeout=30)
            subprocess.run([str(path), "--can2-services"], check=True, cwd=ROOT, timeout=30)
            subprocess.run([str(path), "--can2-unconfigured-status"], check=True, cwd=ROOT, timeout=30)
            subprocess.run([str(path), "--can2-attitude"], check=True, cwd=ROOT, timeout=30)
            subprocess.run([str(path), "--usb-host"], check=True, cwd=ROOT, timeout=30)
            subprocess.run([str(path), "--drive-sil-usb-host"], check=True, cwd=ROOT, timeout=30)
            for mode in ("success","disabled","hardware","frozen","initfail","unverified","invalid","invalidzero","unbound","uncaptured","late"):
                subprocess.run([str(path), "--iwdg-"+mode], check=True, cwd=ROOT, timeout=30)
            subprocess.run([str(path), "--watchdog"], check=True, cwd=ROOT, timeout=30)
            subprocess.run([str(path), "--drive-sil-three-peer"], check=True, cwd=ROOT, timeout=30)
            for mode in ("--usb-input", "--drive-sil-usb", "--drive-sil", "--drive-sil-timeout", "--drive-sil-short-deadline", "--drive-sil-long-deadline", "--drive-sil-invalid",
                         "--drive-sil-stale", "--drive-sil-rs-timeout", "--drive-sil-tx-error", "--drive-sil-compose-error", "--drive-sil-physical", "--drive-sil-physical-unverified", "--drive-sil-physical-no-watchdog", "--drive-sil-estop",
                         "--drive-sil-invalid-model", "--drive-sil-invalid-rs-deadline", "--drive-sil-invalid-wheel-deadline", "--drive-sil-rx-loss", "--drive-sil-gap",
                         "--drive-sil-imu-expiry", "--drive-sil-power-expiry",
                         "--drive-sil-wheel-reference", "--drive-sil-wheel-reference-disabled",
                         "--drive-sil-wheel-reference-active", "--drive-sil-nonlinear", "--drive-sil-nonlinear-gas",
                         "--drive-sil-nonlinear-tx", "--drive-sil-nonlinear-rx"):
                subprocess.run([str(path), mode], check=True, cwd=ROOT, timeout=30)


# C++17 wheel odometry: C620Codec -> MotorService -> wheel positions.
for suffix, flags in [
    ("", []),
    ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / f"test_f446_wheel_odometry{suffix}"
    source = ROOT / "tests" / "test_f446_wheel_odometry.cpp"
    wheel_source = rs06_source / "control" / "estimator" / "WheelOdometry.cpp"
    print(f"[test_f446_wheel_odometry{suffix}] コンパイル", flush=True)
    subprocess.run(rs06_service_common + [str(wheel_source)] + flags +
                   [str(source), "-lm", "-o", str(path)],
                   check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)


# C++17 StateEstimator combines the previously tested C11 IMU and leg fixture
# with all 6 independent CAN axis timestamps. Both sanitizer variants are tested.
for suffix, flags in [
    ("", []),
    ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / f"test_f446_state_estimator{suffix}"
    sources = [
        str(rs06_source / "control" / "estimator" / "StateEstimator.cpp"),
        str(rs06_source / "control" / "estimator" / "LegKinematics.cpp"),
        str(rs06_source / "control" / "estimator" / "WheelOdometry.cpp"),
        str(rs06_source / "control/filter/ImuAttitudeSource.cpp"),
        str(ROOT / "tests" / "test_f446_state_estimator.cpp"),
    ]
    print(f"[test_f446_state_estimator{suffix}] コンパイル", flush=True)
    subprocess.run(
        rs06_service_common + sources + flags +
        ["-lm", "-o", str(path)],
        check=True, cwd=ROOT, timeout=30,
    )
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)


# A host-only 500Hz SIL sequence; it compiles C++17 math but has no CAN actuator.
for suffix, flags in [
    ("", []),
    ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / f"test_f446_sil_control_cycle{suffix}"
    sources = [
        str(rs06_source / "communication" / "can" / "MotorFramePlan.cpp"),
        str(rs06_source / "app" / "ControlCycle.cpp"),
        str(rs06_source / "control" / "controller" / "BalanceControl.cpp"),
        str(rs06_source / "control" / "controller" / "MotorCommand.cpp"),
        str(rs06_source / "control" / "estimator" / "StateEstimator.cpp"),
        str(rs06_source / "control" / "estimator" / "LegKinematics.cpp"),
        str(rs06_source / "control" / "estimator" / "WheelOdometry.cpp"),
        str(ROOT / "tests" / "test_f446_sil_control_cycle.cpp"),
    ]
    print(f"[test_f446_sil_control_cycle{suffix}] コンパイル", flush=True)
    subprocess.run(
        rs06_service_common + sources + flags +
        ["-lm", "-o", str(path)],
        check=True, cwd=ROOT, timeout=30,
    )
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)


# Mathematical MotorCommand preview only (cannot emit CAN/MotorTargets).
for suffix, flags in [
    ("", []),
    ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / f"test_f446_motor_command{suffix}"
    sources = [
        str(rs06_source / "control" / "controller" / "MotorCommand.cpp"),
        str(ROOT / "tests" / "test_f446_motor_command.cpp"),
    ]
    print(f"[test_f446_motor_command{suffix}] コンパイル", flush=True)
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic", "-I", str(F446_APP / "Inc")] + sources + flags +
                   ["-o", str(path)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)


# SIL-only CAN frame plan. The actual STM32 CAN send path is intentionally absent.
for suffix, flags in [
    ("", []),
    ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"]),
]:
    path = OUT / f"test_f446_motor_frame_plan{suffix}"
    sources = [
        str(rs06_source / "communication" / "can" / "MotorFramePlan.cpp"),
        str(rs06_source / "control" / "controller" / "MotorCommand.cpp"),
        str(ROOT / "tests" / "test_f446_motor_frame_plan.cpp"),
    ]
    print(f"[test_f446_motor_frame_plan{suffix}] コンパイル", flush=True)
    subprocess.run(
        ["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
         "-I", str(F446_APP / "Inc")] + sources + motor_codec_sources + flags +
        ["-lm", "-o", str(path)], check=True, cwd=ROOT, timeout=30,
    )
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# F446 asynchronous I2C and BNO055 DRDY with host register fixture.
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    path = OUT / f"test_f446_imu_runtime{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(F446_APP / "Inc"), "-I", str(ROOT / "tests" / "stubs_can1"),
        *[str(rs06_source / name) for name in ("device/I2cPort.cpp", "device/Bno055.cpp",
           "device/f446_imu_runtime.cpp", "control/filter/ImuAttitudeSource.cpp")],
        str(ROOT / "tests" / "test_f446_imu_runtime.cpp"),
        *flags, "-lm", "-o", str(path)],
        check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path), "--auto-cal"], check=True, cwd=ROOT, timeout=30)

for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    path = OUT / f"test_f446_power_board_service{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(F446_APP / "Inc"), str(app_source / "app/PowerBoardService.cpp"),
        str(app_source / "app/RobotSequence.cpp"), *power_codec_sources, power_id_source,
        str(ROOT / "tests/test_f446_power_board_service.cpp"),
        *flags, "-o", str(path)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    path = OUT / f"test_f446_remote_control_service{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(F446_APP / "Inc"), str(app_source / "app/RemoteControlService.cpp"),
        str(ROOT / "tests/test_f446_remote_control_service.cpp"), str(app_source / "app/RobotSequence.cpp"), remote_codec_source,
        str(app_source / "communication/can/ProtocolPayload.cpp"), power_id_source,
        *flags, "-lm", "-o", str(path)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    path = OUT / f"test_f446_diagnostics_service{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(F446_APP / "Inc"), str(app_source / "app/DiagnosticsService.cpp"),
        str(ROOT / "tests/test_f446_diagnostics_service.cpp"), *flags, "-o", str(path)],
        check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    path = OUT / f"test_f446_status_indicator{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(F446_APP / "Inc"), str(app_source / "app/StatusIndicator.cpp"), str(app_source / "device/StatusIndicatorPort.cpp"),
        str(ROOT / "tests/test_f446_status_indicator.cpp"), *flags, "-o", str(path)],
        check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# CAN2 v1の固定ID・予約領域とBE表現を通常・UBSanで検証。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    path = OUT / f"test_f446_protocol_codec{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(F446_APP / "Inc"),
        str(app_source / "communication/can/ProtocolId.cpp"),
        str(app_source / "communication/can/ProtocolPayload.cpp"),
        str(ROOT / "tests/test_f446_protocol_codec.cpp"), *flags, "-o", str(path)],
        check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# F303電源通信の固定IDとpayload。状態機械・実機出力とは接続しない。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    path = OUT / f"test_f446_power_board_codec{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(F446_APP / "Inc"),
        *[str(app_source / ("communication/can/" + name)) for name in
          ("PowerBoardCodec.cpp", "ProtocolId.cpp", "ProtocolPayload.cpp")],
        str(ROOT / "tests/test_f446_power_board_codec.cpp"), *flags, "-o", str(path)],
        check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# Pi操作通信の固定IDとpayload。実機駆動なし。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    path = OUT / f"test_f446_remote_control_codec{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(F446_APP / "Inc"),
        *[str(app_source / ("communication/can/" + name)) for name in
          ("RemoteControlCodec.cpp", "ProtocolId.cpp", "ProtocolPayload.cpp")],
        str(ROOT / "tests/test_f446_remote_control_codec.cpp"), *flags, "-o", str(path)],
        check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# DualSense USB 0x01の想定配置を既存コーデックで復号する。実機のコントローラは未接続。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    path = OUT / f"test_f446_dualsense_layout{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(F446_APP / "Inc"),
        str(app_source / "communication/usb/DualSenseProtocol.cpp"),
        str(ROOT / "tests/test_f446_dualsense_layout.cpp"), *flags, "-lm", "-o", str(path)],
        check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# 試験用ビルドのFAULT復帰長押し判定。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    path = OUT / f"test_f446_bench_reset{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(F446_APP / "Inc"), str(ROOT / "tests/test_f446_bench_reset.cpp"),
        *flags, "-o", str(path)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

# 診断・設定読出しの固定IDとpayload。実機送信なし。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    path = OUT / f"test_f446_diagnostics_codec{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(F446_APP / "Inc"),
        *[str(app_source / ("communication/can/" + name)) for name in
          ("DiagnosticsCodec.cpp", "ProtocolId.cpp", "ProtocolPayload.cpp")],
        str(ROOT / "tests/test_f446_diagnostics_codec.cpp"), *flags, "-o", str(path)],
        check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(path)], check=True, cwd=ROOT, timeout=30)

print("[CubeIDE C++設定回帰試験] 実行", flush=True)
subprocess.run(
    [
        sys.executable,
        "-m",
        "unittest",
        "discover",
        "-s",
        "tests",
        "-p",
        "test_cubeide_cpp_metadata.py",
    ],
    check=True,
    cwd=ROOT,
    timeout=30,
)
print("[CAN通信契約の静的監査] 実行", flush=True)
subprocess.run(
    [sys.executable, "tools/check_can_contract.py"],
    check=True,
    cwd=ROOT,
    timeout=30,
)
subprocess.run(
    [sys.executable, "-m", "unittest", "discover", "-s", "tests", "-p", "test_can_contract.py"],
    check=True,
    cwd=ROOT,
    timeout=30,
)
subprocess.run([sys.executable, str(ROOT / "tests/test_drive_runtime_boundary.py")], check=True, cwd=ROOT, timeout=30)

# F303論理状態のホスト試験。実機電源出力に接続しない。
f303_app = ROOT / "firmware/f303/balancing_f303/App"
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_f303_power_controller{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(f303_app / "Inc"),
                    str(f303_app / "Src/balancing/power/PowerController.cpp"),
                    str(ROOT / "tests/test_f303_power_controller.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

# F303の換算・保護判定とController接続を人工観測で試験。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_f303_power_monitor{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(f303_app / "Inc"),
                    str(f303_app / "Src/balancing/power/PowerController.cpp"),
                    str(f303_app / "Src/balancing/power/PowerMonitor.cpp"),
                    str(ROOT / "tests/test_f303_power_monitor.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

# F303の受信集約、報告、既存F446受信サービスとの対向試験。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_f303_power_can{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(f303_app / "Inc"), "-I", str(F446_APP / "Inc"),
                    *[str(f303_app / ("Src/balancing/power/" + name)) for name in
                      ("PowerController.cpp", "PowerCan.cpp")],
                    *[str(app_source / ("communication/can/" + name)) for name in
                      ("PowerBoardCodec.cpp", "ProtocolId.cpp", "ProtocolPayload.cpp")],
                    str(app_source / "app/PowerBoardService.cpp"),
                    str(ROOT / "tests/test_f303_power_can.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

# F303実HALポートを隔離スタブで検証。実CANの開始や送信は行わない。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_f303_can_port{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(ROOT / "tests/stubs_f303_can"), "-I", str(f303_app / "Inc"),
                    "-I", str(F446_APP / "Inc"),
                    *[str(f303_app / ("Src/balancing/power/" + name)) for name in
                      ("F303CanPort.cpp", "F303CanCycle.cpp", "application.cpp", "PowerController.cpp",
                       "PowerMonitor.cpp", "PowerCan.cpp", "BoardIO.cpp")],
                    *[str(app_source / ("communication/can/" + name)) for name in
                      ("PowerBoardCodec.cpp", "ProtocolId.cpp", "ProtocolPayload.cpp")],
                    str(ROOT / "tests/test_f303_can_port.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

# BoardIOの論理出力境界とLED表示。実GPIOに接続しない。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_f303_board_io{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(f303_app / "Inc"),
                    str(f303_app / "Src/balancing/power/BoardIO.cpp"),
                    str(ROOT / "tests/test_f303_board_io.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

# V3のGPIO極性・停止入力ラッチ・OFF専用出力。物理GPIOには接続しない。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_f303_board_gpio{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(ROOT / "tests/stubs_f303_gpio"), "-I", str(f303_app / "Inc"),
                    str(f303_app / "Src/balancing/power/F303BoardGpio.cpp"),
                    str(ROOT / "tests/test_f303_board_gpio.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

# 全F303論理モジュールとF446受信サービスを模擬基板で接続。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_f303_application{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(f303_app / "Inc"), "-I", str(F446_APP / "Inc"),
                    *[str(f303_app / ("Src/balancing/power/" + name)) for name in
                      ("PowerController.cpp", "PowerMonitor.cpp", "PowerCan.cpp", "BoardIO.cpp", "application.cpp")],
                    *[str(app_source / ("communication/can/" + name)) for name in
                      ("PowerBoardCodec.cpp", "ProtocolId.cpp", "ProtocolPayload.cpp")],
                    str(app_source / "app/PowerBoardService.cpp"),
                    str(ROOT / "tests/test_f303_application.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

# IWDGの起動判断と実Application完了証跡。リセット/レジスタは人工fixture。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_f303_watchdog{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(ROOT / "tests/stubs_f303_can"), "-I", str(f303_app / "Inc"),
                    "-I", str(F446_APP / "Inc"),
                    *[str(f303_app / ("Src/balancing/power/" + name)) for name in
                      ("F303Watchdog.cpp", "application.cpp", "PowerController.cpp",
                       "PowerMonitor.cpp", "PowerCan.cpp", "BoardIO.cpp")],
                    *[str(app_source / ("communication/can/" + name)) for name in
                      ("PowerBoardCodec.cpp", "ProtocolId.cpp", "ProtocolPayload.cpp")],
                    str(ROOT / "tests/test_f303_watchdog.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

# F303実起動経路と既定ブリッジを人工HALで検査。実機開始なし。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_f303_runtime_startup{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(ROOT / "tests/stubs_f303_runtime"), "-I", str(ROOT / "tests/stubs_f303_gpio"),
                    "-I", str(f303_app / "Inc"), "-I", str(F446_APP / "Inc"),
                    *[str(f303_app / ("Src/balancing/power/" + name)) for name in
                      ("F303Startup.cpp", "F303InputBridge.cpp", "F303BoardGpio.cpp",
                       "F303Watchdog.cpp", "F303CanPort.cpp", "F303CanCycle.cpp",
                       "application.cpp", "PowerController.cpp", "PowerMonitor.cpp", "PowerCan.cpp", "BoardIO.cpp")],
                    *[str(app_source / ("communication/can/" + name)) for name in
                      ("PowerBoardCodec.cpp", "ProtocolId.cpp", "ProtocolPayload.cpp")],
                    str(ROOT / "tests/test_f303_runtime_startup.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

    subprocess.run([str(executable), "active"], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable), "logic"], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable), "power-bench"], check=True, cwd=ROOT, timeout=30)

# 独立周期のF303/F446電源連携SIL。物理モータやCANポートは未接続。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_f303_f446_power_sil{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(f303_app / "Inc"), "-I", str(F446_APP / "Inc"),
                    *[str(f303_app / ("Src/balancing/power/" + name)) for name in
                      ("PowerController.cpp", "PowerMonitor.cpp", "PowerCan.cpp", "BoardIO.cpp", "application.cpp")],
                    *[str(app_source / ("communication/can/" + name)) for name in
                      ("PowerBoardCodec.cpp", "ProtocolId.cpp", "ProtocolPayload.cpp")],
                    *[str(app_source / ("app/" + name)) for name in
                      ("PowerBoardService.cpp", "RobotSequence.cpp")],
                    str(ROOT / "tests/test_f303_f446_power_sil.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

# Pi向け受信境界。ROS未導入でも同一Codecを使用して検証。
pi_can = ROOT / "raspberry_pi/src/balancing_can"
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_pi_can_peer{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(pi_can / "include"), "-I", str(F446_APP / "Inc"),
                    str(pi_can / "src/CanPeer.cpp"),
                    *[str(app_source / ("communication/can/" + name)) for name in
                      ("PowerBoardCodec.cpp", "RemoteControlCodec.cpp", "DiagnosticsCodec.cpp",
                       "ProtocolId.cpp", "ProtocolPayload.cpp")],
                    str(ROOT / "tests/test_pi_can_peer.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)

# Pi状態鮮度と要求照合。期限はテスト内の人工設定。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_pi_peer_state{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(pi_can / "include"), "-I", str(F446_APP / "Inc"),
                    str(pi_can / "src/CanPeer.cpp"), str(pi_can / "src/PeerState.cpp"),
                    *[str(app_source / ("communication/can/" + name)) for name in
                      ("PowerBoardCodec.cpp", "RemoteControlCodec.cpp", "DiagnosticsCodec.cpp",
                       "ProtocolId.cpp", "ProtocolPayload.cpp")],
                    str(ROOT / "tests/test_pi_peer_state.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)
# 操作受付候補の状態組合せと固定CAN IDを通常・UBSanで検査する。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_pi_operation_gate{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(pi_can / "include"), "-I", str(F446_APP / "Inc"),
                    str(pi_can / "src/CanPeer.cpp"), str(pi_can / "src/OperationGate.cpp"),
                    *[str(app_source / ("communication/can/" + name)) for name in
                      ("PowerBoardCodec.cpp", "RemoteControlCodec.cpp", "DiagnosticsCodec.cpp",
                       "ProtocolId.cpp", "ProtocolPayload.cpp")],
                    str(ROOT / "tests/test_pi_operation_gate.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)
# 速度指令候補はROS/実CANに接続せず、既存ワイヤCodecと独立した鮮度・上限を検証。
for suffix, flags in [("", []), ("_ubsan", ["-fsanitize=undefined", "-fno-sanitize-recover=all"])]:
    executable = OUT / f"test_pi_motion_candidate{suffix}"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                    "-I", str(pi_can / "include"), "-I", str(F446_APP / "Inc"),
                    str(pi_can / "src/MotionCandidate.cpp"),
                    *[str(app_source / ("communication/can/" + name)) for name in
                      ("RemoteControlCodec.cpp", "ProtocolId.cpp", "ProtocolPayload.cpp")],
                    str(ROOT / "tests/test_pi_motion_candidate.cpp"),
                    *flags, "-o", str(executable)], check=True, cwd=ROOT, timeout=30)
    subprocess.run([str(executable)], check=True, cwd=ROOT, timeout=30)
# ROS 2インターフェースの契約を標準Pythonだけで検証する。
subprocess.run([sys.executable, str(ROOT / "tests/test_pi_ros_interfaces.py")],
               check=True, cwd=ROOT, timeout=30)
# Pi環境構築のplan/checkとsudo失敗時停止を実機・管理者権限なしで検証。
subprocess.run([sys.executable, str(ROOT / "tests/test_pi_setup.py")],
               check=True, cwd=ROOT, timeout=30)
# Web表示キャッシュを人工時計で検証する。
subprocess.run([sys.executable, str(ROOT / "tests/test_pi_web_state.py")],
               check=True, cwd=ROOT, timeout=30)
# 記録管理の入力制限・容量・異常終了を人工条件で検証。
subprocess.run([sys.executable, str(ROOT / "tests/test_pi_recorder.py")],
               check=True, cwd=ROOT, timeout=30)
# vcan本試験は隔離名前空間で実行する。
subprocess.run([sys.executable, str(ROOT / "tests/test_pi_vcan_guard.py")],
               check=True, cwd=ROOT, timeout=30)
subprocess.run([sys.executable, str(ROOT / "tests/test_pi_manual_input_test.py")],
               check=True, cwd=ROOT, timeout=30)
# Webの停止受付順・ESTOP優先順位をROSなしで検証する。
subprocess.run([sys.executable, str(ROOT / "tests/test_pi_operation_queue.py")],
               check=True, cwd=ROOT, timeout=30)
# 単軸試運転ログ解析。実CANを開かず、人工入力だけで確認する。
subprocess.run([sys.executable, str(ROOT / "tests/test_analyze_motor_bench.py")],
               check=True, cwd=ROOT, timeout=30)
subprocess.run([sys.executable, str(ROOT / "tests/test_analyze_six_axis_bench.py")],
               check=True, cwd=ROOT, timeout=30)
subprocess.run([sys.executable, str(ROOT / "tests/test_wheel_calibration.py")],
               check=True, cwd=ROOT, timeout=30)
subprocess.run([sys.executable, str(ROOT / "tests/test_pi_bench_monitor.py")],
               check=True, cwd=ROOT, timeout=30)
# 6軸・2バスの受信キャッシュを人工入力で確認する。
subprocess.run([sys.executable, str(ROOT / "tests/test_pi_six_axis_monitor.py")],
               check=True, cwd=ROOT, timeout=30)
# 6軸変換候補を人工測定から算出し、実際の数学換算へ渡す。
subprocess.run([sys.executable, str(ROOT / "tests/test_motor_conversion_calibration.py")],
               check=True, cwd=ROOT, timeout=45)
# 校正結果のハッシュ・軸順・設定対応の統合確認。
subprocess.run([sys.executable, str(ROOT / "tests/test_runtime_calibration_bundle.py")],
               check=True, cwd=ROOT, timeout=45)
# F303 ADC校正候補は独立の人工計器値で確認する。実機設定は変更しない。
subprocess.run([sys.executable, str(ROOT / "tests/test_f303_adc_calibration.py")],
               check=True, cwd=ROOT, timeout=30)
print("ホスト試験：全件合格")
