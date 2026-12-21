# 検証記録

各記録は当時のコード・環境・試験結果です。最新の実装説明は[全体構成](../architecture.md)、[フォルダ別コード案内](../design/public-api.md)に置き、過去のPASSを現在の実機動作に読み替えません。

## 実機移行前の統合検証（2026-12-13）

[関連14PRの統合検証](prehardware-integration-20261213.md)。専用ブランチで通常/UBSan CTest各124/124、一括ホスト全件、F446 ARM 3構成・F303 ARM 2構成PASS。統合版ROS2/vcan・実機駆動は未確認。master未反映。

## PR #182レビュー版（2026-12-11）

[レビュー前再検証](pr182-review-checkpoint.md) に通常/UBSan CTest各110/110、全ホスト・モデル検証、F446 Release確認を記録。CAD六節リンク候補の通常推定器接続はホスト検証済み。[数値モデルとSILの設計・限界](../design/sixbar-integration-candidate.md)を参照。未マージ、実機校正・通常駆動有効化・DWT実測は未完了。

## 既存基準の検証状況（2026-12-09）

| 対象 | 確認済み | 未確認 |
|---|---|---|
| F446 | ホスト・SIL・通常/UBSan・ARM クロスビルド（Debug/Release/BenchDebug 全 46 ソース）・純 float FPU 化とスタック最適化（制御ティック 2,688 B / `_Min_Stack_Size` 4,096 B）の記録あり | 実機駆動・物理停止・実時間・I2C 物理固着回復の実測 |
| F303 | 電源論理コア・F446 電源連携 SIL・CubeIDE Debug/Release（#136〜#144）・`BASEPRI` IRQ 保護・純 float / 64bit 除算撤廃・TX 競合修正のホスト/ARM 検証あり | ADC/DMA 実動作・実 GPIO 出力・物理 CAN・実 IWDG・実電源 |
| Pi | colcon 4 パッケージ、CTest 内 7 本＋非 vcan Python 結合試験 10 本＋隔離 `vcanbaltest` 結合試験（`VCAN integration PASS`）全件 PASS（`ManualCommandGuard` 廃止・`twist_mux` 直結、SocketCAN エラーマスク限定、Web 操作／Recorder 終了修正、`PeerState` 16bit モジュラ前進窓含む） | ブラウザ実動作・物理 CAN・実機結合 |
| 全体ホスト | 3 機器統合 SIL・FAULT 解除・共通実行所有者・CTest 106/106・`tools/run_host_tests.py` 通常/UBSan 全件・仕様/CAN 契約/Doxygen PASS | 通常駆動接続、実機の 3 機器結合 |

#127の受信Launchは#129の隔離vcanで検証済み。#130で自動試験を統合。[自動実行手順](../development/pi-vcan-test.md)と[検証記録](pi-vcan-host.md)を参照。

速度指令候補のレビュー版は[Pi速度指令候補のホスト検証](pi-motion-candidate-host.md)を参照。ROS送信未接続。

速度入力の試験用ROS接続は[Pi速度候補のROS結合検証](pi-ros-motion-host.md)を参照。実CAN送信未接続。

Web・mux・速度候補・隔離vcanの一括結合は[Pi全経路検証](pi-full-operation-host.md)、全7操作の送受信は[Web明示操作CAN検証](pi-web-operation-can-host.md)、3機器実コードは[3機器統合SIL](three-peer-sil-host.md)、解除許可の接続は[F446 FAULT解除](f446-fault-clear-host.md)、Web/ROS/実vcanとの同時結合は[3機器Web SIL](pi-three-peer-vcan-host.md)、共通実行所有者は[F446周期実行共通化](f446-drive-runtime-common-host.md)を参照。[Pi一括起動・送信Lifecycle検証](pi-runtime-launch-host.md)は#150統合済み。実機用送信は未接続。

## F446の起動処理統合時の基準（e1e279a・過去の記録）

| 項目 | 結果 |
|---|---|
| App自作コード | 98ファイル、46 .cpp、旧 .c 0 |
| CTest・通常/UBSan | 79/79・全件PASS |
| ARM管理ビルド | Debug / Release / BenchDebug すべて0 error / 0 warning |
| 実機 | 書込み、実通信、実時間、物理停止、倒立は未検証 |

出典：[F446起動処理統合](f446-startup-integration.md)。レビュー版とmasterを区別する。#88〜#95はmaster反映済み。

## F303電源基板

- [F303実機検証記録（2026-12-21）](f303-hardware-20261221.md) — USB・非常停止・ADC・VBAT概算照合と未検証事項。

- [PowerControllerの論理境界試験](f303-power-controller-host.md)（実機未接続）
- [PowerMonitorの換算・保護とController結合試験](f303-power-monitor-host.md)（人工fixture）
- [PowerCanの要求処理とF446対向試験](f303-power-can-host.md)（ホストフレーム接続）
- [BoardIOの論理出力境界・LED表示](f303-board-io-host.md)（実GPIO未接続）
- [CubeF3開発環境とARMリンク検証](f303-cube-environment.md)（試験ELFのみ・書き込み禁止）
- [F303生成プロジェクトと入力HAL接続](f303-cube-project-host.md)（CubeIDE Debug/Release、実機書込み禁止）
- [F303電源CAN HALポート](f303-can-port-host.md)（模擬HAL、実CAN未接続）
- [F303 CAN周期統合](f303-can-cycle-host.md)（模擬HAL・適用/送信再確認、実CAN開始なし）
- [F303 CAN TX終端・期限管理](f303-can-tx-host.md)（模擬HAL、期限値未確定）
- [F303 IWDG起動・周期完了更新](f303-watchdog-host.md)（模擬HAL、既定無効）
- [F303 V3回路照合・GPIO入力とOFF専用適用](f303-board-gpio-host.md)（回路/BOM/ネットリスト・模擬HAL、ON禁止）
- [F303 BUS READYへの状態遷移改訂](f303-bus-ready-host.md)（F303-03改訂、実負荷未検証）
- [F303 GPIO出力適用・停止再確認](f303-gpio-commit-host.md)（模擬レジスタ、既定ON禁止）
- [F303 最終起動経路](f303-runtime-startup-host.md)（模擬HAL、既定ON/CAN/IWDG禁止）
- [applicationの全論理モジュール統合](f303-application-host.md)（模擬基板）
- [F303・F446独立周期の電源連携SIL](f303-f446-power-sil.md)（電源状態と運転状態の接続）

## Raspberry Pi

- [三機器ロジックベンチ実機検証（2026-12-12）](three-peer-logic-bench-20261212.md)（診断FW・amd64 VM・非駆動）

- [Pi CAN受信境界](pi-can-peer-host.md)（ROS未接続）
- [Pi 状態鮮度・要求照合](pi-peer-state-host.md)（ホスト検証・ROS未接続）
- [Pi ROS 2インターフェース](pi-ros-interfaces-host.md)（公式パーサー・静的試験）
- [Pi環境構築スクリプト](pi-setup-host.md)（APT・実導入・colcon）
- [Pi ROS 2受信ノード](pi-ros-receive-host.md)（colcon・loopback Zenoh）
- [Pi ROS 2操作受付](pi-ros-operation-host.md)（人工フレーム・候補・応答照合）
- [Pi SocketCAN/vcan結合試験](pi-vcan-host.md)（隔離・実SocketCAN送受信）
- [Pi 手動mux](pi-manual-mux-host.md)（実twist_mux・Zenoh・鮮度）
- [Pi Web状態モニター](pi-web-monitor-host.md)（ROS購読・HTTP・鮮度）
- [Pi Web rosbag2記録](pi-web-recording-host.md)（選択/全公開トピック・実MCAP読戻し）
- [Pi Web明示操作](pi-web-operation-host.md)（人工フレームによるHTTP・ROSサービス結合）
- [Pi 監視・記録Launch](pi-monitor-launch-host.md)（実Launch・HTTP・終了時MCAP確定、#125/#126のpeer回帰）
- [Pi Web非駆動入力](pi-web-input-test-host.md)（試験セッション・HTTP・期限）
- [Pi 外部監視HTTP境界](pi-remote-monitor-host.md)（LAN HTTP受付・Origin・token検査）

## 機能別の記録

### 最新の統合・起動・停止

- [Gemini 975e893 再レビュー対応：不具合修正・MCU計算/スタック最適化・過剰制約削減](gemini-975e893-opt-and-fixes-host.md)
- [F446起動処理統合と初期化失敗伝達](f446-startup-integration.md)
- [F446 AppのC++移行統合検証](f446-all-cpp.md)
- [通常運転の停止専用CAN送信経路](f446-stop-output.md)
- [F446 IWDG実機用アダプタ](f446-iwdg-adapter.md)
- [単軸試運転の明示操作接続](f446-bench-operation.md)
- [BenchDebug専用起動とCAN IRQの排他検証](f446-bench-startup.md)
- [Application実行境界の分離](f446-application-runtime-refactor.md)
- [F446 Application通常運転のSIL統合](f446-drive-cycle-sil.md)
- [F446 PR #68統合版のARMクロスビルド](f446-crossbuild-20261126.md)
- [F446の小規模ファイル統合](f446-file-consolidation.md)

### 周期・状態機械・安全・診断

- [F446 ARM準備診断](f446-arm-readiness.md)
- [RobotSequenceのホスト検証](robot-sequence-host.md)
- [F446 ControlCycleのC++17本体化・ホスト検証](f446-control-cycle-core-host.md)
- [F446 Applicationの共通時計・周期診断](f446-application-timing-host.md)
- [Applicationの観測周期と統合SIL](f446-application-observation-cycle-host.md)
- [制御周期の完了監視とIWDG更新境界](f446-cycle-watchdog-host.md)
- [診断イベント管理（論理層）](f446-diagnostics-service-host.md)
- [F446 RGB・ブザー出力境界](f446-indicator-output-host.md)
- [LED/Buzzer論理表示と非ブロッキング道具](f446-status-indicator-host.md)
- [旧C11状態機械・観測ストアの廃止](f446-legacy-observation-retirement.md)

### CAN・モータ・試運転

- [通常運転とSILの周期送信管理共通化](f446-motor-periodic-tx.md)
- [F446 CANイベント回収・配送の検証](f446-can-event-dispatch-host.md)
- [F446 CAN1/CAN2共通受信ランタイムのホスト検証](f446-dual-can-runtime-host.md)
- [F446 CAN1の起動・割込みの検証](f446-can1-runtime-host.md)
- [F446 共通CANポートとRS06のホスト検証](f446-can1-rs06-port-host.md)
- [CANランタイムの6軸観測接続](f446-runtime-motor-observation-host.md)
- [モータ通信コーデックのC++統合](f446-motor-codecs-cpp.md)
- [RS06 4軸の模擬CAN検証](motor-service-rs06-host.md)
- [F446 MotorCommand 6軸変換・飽和のSIL検証](f446-motor-command-host.md)
- [6軸CANフレーム構築・2バス優先順位（SIL）](f446-motor-frame-plan-host.md)
- [旧C11送信モデルのC++実装への統合](f446-c-scheduler-migration.md)
- [独立単軸試運転のC++統合](f446-motor-bench-cpp.md)
- [単軸試運転：RX期限をCANポートへ集約](motorbench-rx-owner.md)
- [C620受信順の累積位置と連続性の検証](f446-c620-continuity-host.md)

### 推定・制御数学

- [F446 通常とSILの駆動実行共通化](f446-drive-execution.md)
- [F446 車輪原点再設定の統合](f446-wheel-reference.md)
- [F446 6軸・IMU同一周期StateEstimatorのホスト検証](f446-state-estimator-host.md)
- [F446 校正座標での関節範囲評価](f446-joint-range-host.md)（レビュー版、実機値なし、駆動許可を生成しない）
- [F446 C++17 車輪オドメトリのホスト検証](f446-wheel-odometry-host.md)
- [BNO055非同期取得・姿勢フィルタ接続](f446-bno055-observation-host.md)
- [F446 C++17 BalanceControl・500 Hz SIL周期結合の検証](f446-sil-control-cycle-host.md)
- [BalanceControlのC++数値演算統合](f446-balance-math-cpp.md)
- [脚運動学・VMCのC++統合](f446-leg-math-cpp.md)
- [姿勢フィルタのC++統合](f446-attitude-math-cpp.md)

### 操作・電源・USB・CAN2

- [操作入力のC++統合](f446-operator-cpp.md)
- [復号済み操作入力のC++17境界](f446-remote-service-host.md)
- [F446 DualSense USB入力境界](f446-dualsense-input-host.md)
- [F446 USB Host転送とHCD接続](f446-usb-host-transport.md)
- [F303電源の論理観測](f446-power-service-host.md)
- [F446 CAN2 電源状態の受信境界（ホスト検証）](f446-power-status-receive-host.md)
- [F446 CAN2通信の非駆動統合](f446-can2-service-integration-host.md)
- [CAN2自作通信の受信分類ホスト検証](f446-can2-rx-routing-host.md)
- [CAN2受信フィルタのホスト検証](f446-can2-filter-plan-host.md)
- [CAN2 v1共通コーデックのホスト検証](f446-protocol-codec-host.md)
- [F303電源通信コーデックのホスト検証](f446-power-board-codec-host.md)
- [Raspberry Pi操作通信コーデックのホスト検証](f446-remote-control-codec-host.md)
- [診断・設定読み出しコーデックのホスト検証](f446-diagnostics-codec-host.md)

### 初期設計・移行前・過去の監査（履歴）

- [CAN通信契約の静的照合（Issue #6）](can-contract-audit.md)
- [制御コア状態機械の仕様差分監査](core-mode-contract-audit.md)
- [C++17集中移植前のmaster基準検証（2026-11-12）](cpp17-migration-preflight-20261112.md)
- [STM32F446ヘッドレスクロスビルドの検証記録](f446-crossbuild-20261109.md)
- [F446自作C11/C++ファイルの機能別一括配置（構造変更PR）](f446-module-layout.md)
- [F446ソース配置統合と検証手順](f446-source-layout.md)
- [Issue #10：センサ・操作入力のホスト検証](issue10-observation-host.md)
- [Issue #5：CANスケジューラの仮想時刻ホスト検証](issue5-can-scheduler-host.md)
- [Issue #7：脚運動学の数学fixture・ホスト検証](issue7-kinematics-host.md)
- [Issue #9：固定脚長PD・Roll PDホスト検証](issue9-leg-pd-host.md)
- [Issue #9：Yaw PIホスト検証](issue9-yaw-pi-host.md)

## 合否の意味

PASSは記録された条件で試験が成功したこと、FAILは実行後の失敗、NOT RUN / NOT VERIFIEDは未実施・証拠不足です。ホスト・ARMビルド・実機を別々に記録します。[実機受入条件](../todo/verification.md)は変更していません。

- [ガスシリンダ補償IF](f446-gas-cylinder-compensation.md)：VMC後の補償と数値失敗時の停止（Issue #9）。
