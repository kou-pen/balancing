# Gemini 975e893 再レビュー対応：不具合修正・MCU計算/スタック最適化・過剰制約削減

基準コミット `975e893`（PR #176 統合後）、作業ブランチ `feat/gemini-975e893-opt-and-fixes`（2026-12-09）。

## 変更概要

| 対象 | 主な修正・最適化内容 |
|---|---|
| F303 (`firmware/f303`) | `F303CanPort::submitValidated()` の TX 競合リカバリ誤発火修正、`F303Clock::start()` の TRCENA+DSB 順序修正と 64bit 除算撤廃、`F303CanCycle` 参照渡し化と 1-tick 許容、`F303IrqGuard.hpp`（`BASEPRI` 導入・Priority 0 EXTI 非遮断）、`F303InputBridge` 到達不能分岐削除、`PowerController` `Stage::Off` 緩和、`stm32f3xx_it.c` sticky `FOV0` 解除と `LED_STATUS` 消灯、`PowerMonitor` 純 float 化、`BoardIO` トグル時刻化、`PowerCanRx` 容量 8→4、ID デコード switch 化、`F303BoardGpio::forceOff()` の `GPIOB->BRR` 書込み、`DBG_IWDG_STOP` の Release ビルド限定化、最小スタック `0x1000` 化、コンパイルフラグ最適化（Debug `-Og` / Release `-O2 -DNDEBUG`） |
| F446 (`firmware/f446`) | `BalanceControl` 停止時固定保持（`exp()` 廃止）、制御・運動学・コーデックの純 float 化と事前計算、`StateEstimator` の RS06 非有限角度（NaN/Inf）検出と `LegFeedbackUnavailable` 優先順維持、`ProtocolId` switch 化、`DriveExecution::poll()` stop-only `zeroAge=6000u` と状態整合、`DriveRuntime` 参照渡し化、`CanPort` `RFOM0` 有界待機、`Bno055` `0x0311`（10 ms 周期）対応と状態ポーリング間引き、`I2cPort` IRQ 保護と 9-clock 回復、`F446Watchdog` の `DBG_IWDG_STOP` Release 限定化と `reload == 0` 拒否、`f446_imu_runtime` `stationaryThroughout` 任意化、`CanClock` / `StatusIndicator` / `DriveExecution` 通常経路の 64bit 除算削除、`F446Host` `.bss` 移動、`Can2ServiceLink` 遅延エンコード、`MotorCanLink::queueZero()` 定数化、最小スタック `0x1000` 化、コンパイルフラグ最適化（Debug/BenchDebug `-Og` / Release `-O2 -DNDEBUG`） |
| Raspberry Pi (`raspberry_pi/src`) | `monitor.launch.py` SocketCAN エラーマスク限定とフィルタ削減、`CanReceiveNode.cpp` の `CAN_ERR_CRTL_ACTIVE` 許容、操作キュー `STOP`/`EMERGENCY_STOP` 非失効化と `at` 更新、`monitor.js` の一時失敗時 `opToken` 維持・`keepalive` 緩和・非表示タブ停止、`state.py` ストリーム上限スケーリング・`has_sample` 先行判定・時計サンドイッチ、`MotionCandidate.cpp` float 境界許容、`monitor.py` / `recorder.py` の終了・例外・fd・disk_usage 修正、`ManualCommandGuard.cpp` 削除と `twist_mux` 直結、`manual_command.launch.py` Zenoh URI 初期化、`correlation_id` / `PeerState` uint16 周回 / `TwistStamped` / `.local` mDNS 制約緩和 |

## 検証結果（最終編集後に実行）

### 1. ホスト・SIL・Pi 単体／結合試験
- `cmake --build build/host-cmake -j 6 && ctest --test-dir build/host-cmake --output-on-failure`: **106/106 PASS**（RS06 `NaN`/`±Inf` 回帰、`--iwdg-invalidzero`、`0x0311` `<10 ms` 抑制、`--auto-cal` を含む）。
- `python3 tools/run_host_tests.py`: **終了コード 0（`ホスト試験：全件合格`）**（通常ビルド＋UBSan `-fsanitize=undefined -fno-sanitize-recover=all` 全件）。
- Pi `colcon build`（4パッケージ：`balancing_interfaces`, `balancing_can`, `balancing_web`, `balancing_bringup`）: **PASS**。
- Pi 非 vcan Python 結合/単体試験 **10/10 PASS**:
  - `tests/test_pi_ros_receive.py`
  - `tests/test_pi_ros_operation.py`
  - `tests/test_pi_ros_recording.py`
  - `tests/test_pi_web_monitor.py`
  - `tests/test_pi_web_operation.py`
  - `tests/test_pi_web_input_api.py`
  - `tests/test_pi_remote_monitor_api.py`
  - `tests/test_pi_manual_mux.py`
  - `tests/test_pi_monitor_launch.py`（`isolated_vcan=False`）
  - `tests/test_pi_vcan_runner.py`
  （上記とは別に CTest / `run_host_tests.py` 内の Pi Python 試験 7 本も全件 PASS。）

### 2. ARM クロスビルド・ELF サイズ・スタック実測
- F303（`python3 tools/build_f303_project.py`、CubeIDE プロジェクト構成・リンク・ベクタ検査 PASS、0 error / 0 warning）:
  - Debug: `text = 31,644 B`, `data = 40 B`, `bss = 5,536 B`（計 `37,220 B`）
  - Release: `text = 29,540 B`, `data = 40 B`, `bss = 5,536 B`（計 `35,116 B`）
  - Release 自作オブジェクト（HAL/Core 除外）の未定義シンボル：`__aeabi_d*` **0 件**、`__aeabi_uldivmod` **0 件**。
- F446（`python3 tools/regenerate_cubeide_f446.py && python3 tools/verify_f446_build.py`、全 46 ソース・Debug/Release/BenchDebug 検証 PASS）:
  - Debug: `text = 103,136 B`, `data = 628 B`, `bss = 20,064 B`（計 `123,828 B`）
  - Release: `text = 93,188 B`, `data = 628 B`, `bss = 20,064 B`（計 `113,880 B`）
  - BenchDebug（`balancing_f446_bench.elf`）: `text = 40,752 B`, `data = 12 B`, `bss = 21,040 B`（計 `61,804 B`）
  - Release `App/**/*.o` 未定義シンボル検査（`arm-none-eabi-nm -u`）：`__aeabi_d*`・`exp`・`lround`・`remainderf`・`hypotf`・`sqrtf` **すべて 0 件**。`CanClock` から `__aeabi_uldivmod` 消滅（残存 4 ファイル `DriveExecution.o` / `StatusIndicator.o` / `Can2ServiceLink.o` / `DiagnosticsService.o` は起動・非定常／診断経路）。
  - Release 制御ティック主要スタック鎖（`-fstack-usage` `.su` 実測、基準 `975e893` の `6,832 B` に対して）:
    - `balancing_app_control_tick` (`168 B`) + `Application::controlTick` (`656 B`) + `drive_runtime::step` (`24 B`) + `DriveRuntimeExecution::step` (`168 B`) + `DriveExecution::step` (`280 B`) + `ControlCycle::step` (`680 B`) + `StateEstimator::update` (`712 B`) = **計 `2,688 B`**（リンカスクリプト `_Min_Stack_Size = 0x1000` / `4,096 B`）。

### 3. 静的契約・メタデータ・ドキュメント検査
- `python3 tools/validate_specs.py`: PASS
- `python3 tools/check_can_contract.py`: PASS
- `python3 tests/test_drive_runtime_boundary.py`: PASS
- `python3 tools/sync_cubeide_cpp.py --check`: PASS
- `doxygen Doxyfile`: PASS

## 未検証 / NOT RUN・NOT VERIFIED
- **隔離 `vcanbaltest` 結合試験 3 件（NOT RUN）**: `tests/test_pi_vcan_integration.py`、`tests/test_pi_full_operation.py`、`tests/test_pi_monitor_launch.py`（`isolated_vcan=True`）は `/usr/local/bin/balancing-vcan-test` が別ワークツリーを参照する前提と権限分離のため本ワークツリーでは未実行。
- **実機ハードウェア検証全般（NOT VERIFIED）**: STM32 実機書込み、IWDG 実リセット、`DBG_IWDG_STOP` の Release 実動作、物理 CAN 通信、電源プリチャージ・ON 遮断・BNO055 I2C 応答（特に `0x0311` 実機および 400 kHz 配線）、モータ駆動・倒立制御は未検証。
