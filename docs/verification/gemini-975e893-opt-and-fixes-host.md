# Gemini 975e893 再レビュー対応・MCU 最適化 検証記録

- **基準コミット**: `975e893`（PR #176 統合後）
- **対象ブランチ**: `feat/gemini-975e893-opt-and-fixes`（ローカル検証・未 push）
- **記録日**: 2026-12-09

---

## 1. 変更の全体像

再レビュー（`gemini_rereview_975e893.md`）で抽出した **不具合修正**・**Cortex-M4F 向け計算／スタック最適化**・**過剰制約／冗長コード削減** を基板ごとに実施しました。実機依存の未確定パラメータ（CAD 寸法、校正値、実機保護閾値、`productionRuntimeConfig{}` / `productionConfig{}` の未設定状態）は変更していません。

### 1.1 STM32F303（電源基板：`firmware/f303`）

- **不具合修正**
  - `F303CanPort::submitValidated()`: TX 送信競合時に誤ってリカバリ／緊急停止へ遷移する問題を修正。全 3 スロット未回収時は `Busy` を返し、`inspectTx()`〜`HAL_CAN_AddTxMessage()` 間の極小窓で再利用された場合も新規 TX の `RQCP` を壊さず旧スロットのみ保守的に未確認失敗扱いとするよう変更。
  - `F303Clock::start()`: DWT 初期化で `TRCENA` 有効化と `__DSB()` の順序を修正。
  - `F303CanCycle.cpp`: `completionStillValid()` の 1-tick 許容整合、停止時の `cancelForShutdown()` 使用。
  - `stm32f3xx_it.c`: `HAL_CAN_ErrorCallback` での sticky `HAL_CAN_ERROR_RX_FOV0` 解除、例外遮断 `exception_power_off()` での `LED_STATUS_Pin` 消灯。
  - `F303InputBridge.cpp`: 到達不能だった `if (!input.pendingTicks)` 分岐を削除。
- **MCU 計算・割り込み・スタック最適化**
  - `F303IrqGuard.hpp` を新設し、CAN/ADC/TIM 排他を `PRIMASK` 全面遮断から **`BASEPRI`（優先度 1 以上マスク）** へ移行（優先度 0 の非常停止 EXTI を遮断しない）。
  - `F303BoardGpio::forceOff()` を `GPIOB->BRR` 直接書込みへ変更。
  - `F303Clock::sample()` の 64bit 除算（`__aeabi_uldivmod`）を 32bit 差分 `/ 72u` へ置換し、アイドル時（`ticks == 0`）の呼出しを削除。
  - `PowerMonitor.cpp` を純 `float` 化、`BoardIO.cpp` の 64bit 剰余をトグル時刻加算へ置換、`F303CanCycle` を参照渡し化、`PowerCanRx::capacity` を 8 から 4 へ削減、受信 ID 判定を `switch` 化。
  - `_Min_Stack_Size` を `0x400` から `0x1000`（4,096 B）へ引き上げ、CubeIDE の `.cproject` と `tools/build_f303_project.py` に `-fno-exceptions -fno-rtti -fno-math-errno -fsingle-precision-constant -Wdouble-promotion` と Debug `-Og` / Release `-O2 -DNDEBUG` を設定。
- **過剰制約の緩和**
  - `PowerController` の `Stage::Off` における `canStart` 制約を緩和。
  - `F303Watchdog` の `DBG_IWDG_STOP` 拒否を Release ビルド（`NDEBUG` 定義時）限定にし、Debug 時のデバッガ接続を許容。

### 1.2 STM32F446（主制御基板：`firmware/f446`）

- **不具合修正**
  - `BalanceControl::advancePositionReference()`: 目標速度 0 時に `exp()` で目標位置がドリフトする問題を修正し、目標位置を固定保持（上限クランプ付き）へ変更。あわせて `tools/linear_sim.py`・`tests/test_linear_sim.py`・`docs/specs/control/balance_vmc.md` を同一更新則へ整合。
  - `StateEstimator.cpp`: RS06 角度が `NaN` / `±Inf` の場合に未解エラー（`LeftLegUnsolved` / `RightLegUnsolved`）を返し、同一脚の相方が `!fresh` の場合は `LegFeedbackUnavailable` を優先。
  - `DriveExecution::poll()`: stop-only の `zeroAge` を `6000u` に整合し、正しい `RobotState` を渡すよう修正。
  - `CanPort.cpp`: `RFOM0` 解放の有界スピン待ちを追加。
  - `Bno055.cpp`: 旧 FW（`0x0311`）の 100 Hz 時間駆動読出し（`Step::LegacyWait`、10 ms 以上経過）に対応し、`Step::Status` のポーリング間隔（1 ms）を設定。
  - `I2cPort.cpp`: エラー解放時の `__disable_irq()` 保護と、`recover()` への 9-clock SCL / STOP GPIO バス回復を追加。
  - `F446Watchdog.cpp`: `reload == 0` および `reload > 0x0fffu` を全ビルドで拒否。
- **MCU 計算・メモリ・スタック最適化**
  - 制御・運動学・コーデック・IMU フィルタ（`BalanceControl`, `MotorCommand`, `WheelOdometry`, `Rs06Codec`, `C620Codec`, `ImuAttitudeSource`, `LegKinematics`, `StateEstimator`）を **純 `float` FPU 演算** へ統一し、設定妥当性・スケール係数をコンストラクタで事前計算、`ProtocolId.cpp` を `switch` 化。
  - `DriveRuntime` / `DriveRuntimeExecution` / `DriveExecution` / `ControlCycle` の入出力を参照渡しへ変更し、`motorObservation()` を `const MotorObservationSnapshot*` 返却へ変更。
  - `CanClock::sample()`、`StatusIndicator`、`DriveExecution` 通常経路から 64bit 除算（`__aeabi_uldivmod`）を撤廃。
  - `f446_usb_host_port.cpp` の `F446Host`（約 2.7 KB）を `.data` から `.bss` へ移動し、完了時のみイベントをコピーするよう変更。
  - `Can2ServiceLink` のテレメトリを送信時遅延エンコード化、`MotorCanLink::queueZero()` を `constexpr` 化。
  - `_Min_Stack_Size` を `0x400` から `0x1000`（4,096 B）へ引き上げ、CubeIDE の `.cproject` と `tools/sync_cubeide_cpp.py` に `-fno-math-errno -Wdouble-promotion -fsingle-precision-constant` と Debug/BenchDebug `-Og` / Release `-O2 -DNDEBUG` を設定。
- **過剰制約・冗長コード削減**
  - `F446Watchdog` の `DBG_IWDG_STOP` 拒否を Release ビルド（`NDEBUG` 定義時）限定へ緩和し、有効な IWDG プリスケーラ／リロード範囲を許容。
  - `f446_imu_runtime.cpp`: `stationaryThroughout` 未指定時は `Disarmed` 状態の自動校正を許可し、明示キャンセル（`balancing_f446_cancel_imu_calibration()`）で自動再開を抑止。`docs/specs/control/state_estimation.md` および `docs/specs/protocols/bno055_i2c.md` にも両方式の契約を明記。
  - `DualSenseProtocol` のパケット間隔・サイズ制約と、到達しない `uint64_t` 枯渇ラッチを整理。

### 1.3 Raspberry Pi（監視・Web・ROS 2：`raspberry_pi/src`）

- **不具合修正**
  - `monitor.launch.py` / `CanReceiveNode.cpp`: SocketCAN エラーマスクを `#000001C5` へ限定し、`CAN_ERR_CRTL_ACTIVE` を正常復帰として許容、未使用 CAN フィルタ 7 件を削除。
  - `operation_test.py`: `STOP` / `EMERGENCY_STOP` が 0.25 秒で失効しないよう修正し、重複受付時に `at` を更新。
  - `monitor.js`: 一時的なポーリング失敗で `opToken` を消去しないよう修正、`keepalive` `release` 時の 150 ms 中断を撤去、非表示タブ時のポーリングを停止。
  - `state.py`: ストリーム期限スケーリング、`has_sample` 先行判定、時計サンドイッチ取得を修正。
  - `MotionCandidate.cpp`: `float` 境界での丸め誤差を許容。
  - `monitor.py` / `recorder.py`: 終了時の `recorder.close(timeout=8)` 例外保護、`_launching` 例外時解放、`_kill_sent` ガード、fd リーク修正、アイドル `wait()`、1 Hz `disk_usage` 間引き。
  - `manual_command.launch.py`: 親環境の Zenoh URI 変数を明示解除。
  - `tests/test_pi_web_operation.py`: 構文エラーを修正。
- **冗長構成・過剰制約削減**
  - 重複していた `ManualCommandGuard.cpp` を削除し、`twist_mux` から `CanReceiveNode`（`cmd_vel`）へ直接接続。
  - `PeerState` の要求番号を 16bit モジュラ前進窓（`1 <= (uint16_t)(id - lastId) < 0x8000`）へ更新し、65535→0 周回を許容しつつ直近番号の再利用による遅延応答誤照合を防止。あわせて `correlation_id`、`TwistStamped` の `frame_id` / epsilon、mDNS (.local) の LAN 接続制約を緩和。

---

## 2. ARM ビルド・メモリ・スタック実測

| 指標 | 基準 (`975e893`) | 今回実測（最終編集後） |
|---|---|---|
| F446 Release 制御ティック主要スタック鎖 (`.su`) | 6,832 B | **2,688 B**（`_Min_Stack_Size` = 4,096 B） |
| F446 Debug ELF (`text` / `data` / `bss`) | — | 103,136 B / 628 B / 20,064 B |
| F446 Release ELF (`text` / `data` / `bss`) | — | 93,188 B / 628 B / 20,064 B |
| F446 BenchDebug ELF (`balancing_f446_bench.elf`) | — | 40,752 B / 12 B / 21,040 B |
| F446 Release `App/**/*.o` 倍精度 / libm (`__aeabi_d*`, `exp`, `lround`, `remainderf`, `hypotf`, `sqrtf`) | 多数残存 | **すべて 0 件** |
| F446 `CanClock` の `__aeabi_uldivmod` | ISR 内で呼出し | **0 件**（残存 4 ファイルは起動・診断等の非定常経路のみ） |
| F303 Debug ELF (`text` / `data` / `bss`) | — | 31,468 B / 40 B / 5,536 B |
| F303 Release ELF (`text` / `data` / `bss`) | — | 29,500 B / 40 B / 5,536 B |
| F303 Release 自作オブジェクト `__aeabi_d*` / `__aeabi_uldivmod` | 残存 | **すべて 0 件** |

F446 Release 制御ティック `.su` 内訳:
`balancing_app_control_tick` (168 B) + `Application::controlTick` (656 B) + `drive_runtime::step` (24 B) + `DriveRuntimeExecution::step` (168 B) + `DriveExecution::step` (280 B) + `ControlCycle::step` (680 B) + `StateEstimator::update` (712 B) = **2,688 B**。

---

## 3. 検証結果一覧

| 検証項目 | コマンド | 結果 |
|---|---|---|
| ホスト CMake / CTest | `cmake --build build/host-cmake -j 6 && ctest --test-dir build/host-cmake --output-on-failure` | **PASS (106/106)** |
| ホスト通常 + UBSan 全件 | `python3 tools/run_host_tests.py` | **PASS (終了 0)** |
| Python LQR シミュレータ試験 | `python3 -m unittest -v tests/test_linear_sim.py` | **PASS (19/19)** |
| F303 ARM クロスビルド (Debug / Release) | `python3 tools/build_f303_project.py` | **PASS (0 error / 0 warning)** |
| F446 CubeIDE 再生成 + 3構成 ELF 検証 | `python3 tools/regenerate_cubeide_f446.py && python3 tools/verify_f446_build.py` | **PASS (46/46 ソース)** |
| Pi ROS 2 `colcon build` (4パッケージ) | `colcon build --base-paths raspberry_pi/src ...` | **PASS (4/4)** |
| Pi 非 vcan Python 結合/単体試験 | `test_pi_ros_{receive,operation,recording}`, `test_pi_web_{monitor,operation,input_api}`, `test_pi_remote_monitor_api`, `test_pi_manual_mux`, `test_pi_monitor_launch` (`isolated_vcan=False`), `test_pi_vcan_runner` | **PASS (10/10)**（CTest 内 7 本とは別に追加実行） |
| Pi 隔離 `vcanbaltest` 結合試験（固定ランナー） | 固定ランナーへ `07a4dce` を一時 detached checkout → `colcon build` → `./tools/request_pi_vcan_test.sh`（終了後元ブランチ復元） | **PASS (`VCAN integration PASS`)**（全7操作・Web速度→LQR/VMC→模擬RS06/C620・3機器統合・MCAP含む） |
| 仕様・CAN契約・境界・メタデータ・Doxygen | `validate_specs.py`, `check_can_contract.py`, `test_drive_runtime_boundary.py`, `sync_cubeide_cpp.py --check`, `doxygen Doxyfile` | **PASS (全件)** |

---

## 4. 未検証（NOT VERIFIED）

- **実機ハードウェア検証全般（NOT VERIFIED）**:
  - STM32 実機書込み、実 IWDG リセット、Release 構成での `DBG_IWDG_STOP` 動作、物理 CAN 通信、電源プリチャージ／遮断、BNO055 実機応答（特に `0x0311` および 400 kHz 配線）、`I2cPort::recover()` の PB6/PB7 オープンドレイン 9-clock GPIO 回復波形、モータ駆動・倒立制御は未検証。
  - **Debug ビルドの運用注意**: `DBG_IWDG_STOP` の拒否は Release（`NDEBUG` 定義）ビルド限定としたため、モータ電源を投入する実機ベンチ／駆動試験は原則 Release ビルドで行い、Debug ビルドでブレークポイント停止する際は物理非常停止または電源遮断を併用すること。
