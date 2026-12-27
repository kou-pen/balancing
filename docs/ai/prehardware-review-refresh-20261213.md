# 実機移行前・最新統合系列の独立レビュー依頼（2026-12-13）

対象: kou-pen/balancing。コード基準: `1d9766ae404eee77ec9659983b93cb100d779f22`（PR #220 HEAD）。レビュー用ブランチ: docs/prehardware-review-refresh。VM: /home/dev-admin/chatgpt-workspace/balancing-prehardware-review-refresh。レビュー開始時に git rev-parse HEAD と git diff --stat 5cd4c15...HEAD を保存する。旧統合版 cbfc3c914d1eaceff449ba52d9be48754ab6529d は祖先であることを git merge-base --is-ancestor で確認済み。個別PR・masterのマージは行っていない。旧 [統合レビュー依頼](prehardware-review-20261213.md) は当時の記録として保存する。

## 旧統合版からの変更とレビュー入口

| 対象 | 現状・見るコード |
|---|---|
| 校正・モデル | 片脚質量の二重計上、十進半周境界の修正、生成LQRと実C++演算の照合。tools/physical_candidate.py、assemble_runtime_calibration.py |
| 通常F446 | Physical/fixtureドメイン分離、関節停止余裕評価、認定済み固定設定から通常のCAN所有者へ結合。F446RuntimeConfig.hpp、DriveRuntime.cpp、DriveExecution.cpp、StateEstimator.cpp、MotorFramePlan.cpp |
| F303 | 単体電源試験用PowerBenchと通常・LogicBenchの分離。F303Startup.hpp、F303InputBridge.cpp、PowerController.cpp |
| F446単軸/6軸 | 既存MotorBench、SixAxisBench、BenchDebugの2バス・IRQ・IWDG、開始応答と同周期FAULT整合。App/bench、balancing_f446_bench_bridge.h、main.c |
| Pi | #209/#210物理明示操作、#215/#216専用runner・隔離検証、#217 Web3scope、#218受信専用6軸、#219認定値付き手動速度、#220終了競合修正。monitor.launch.py、six_axis_monitor.launch.py、CanReceiveNode.cpp、OperationGate.cpp、MotionCandidate.cpp、monitor.py、manual_input_test.py、operation_test.py |
| テスト | tests/test_f446_bench_runtime.cpp、test_f446_sil_control_cycle.cpp、test_pi_vcan_integration.py、test_pi_physical_web_motion_vcan.py、test_pi_six_axis_monitor_vcan.py、test_pi_full_operation.py |

仕様・方針の正本は [AGENTS.md](../../AGENTS.md)、[仕様索引](../spec-index.md)、[ロードマップ](../todo/roadmap.md)、[運転仕様](../specs/behavior/robot_operation.md)。過去文書の「未接続」は現行コードと照合する。追加の空間シミュレーション枝など、この系列に含まれないものは本レビューで統合済みとしない。

## 実機移行の残件

| 対象 | 実装済みの境界 | 未完・採用前に必要なこと |
|---|---|---|
| F446通常 | 認定済み構成の物理駆動結合、条件不成立時の停止専用fallback | productionRuntimeConfigは空。実測機構、静止証明、独立機構安全、IMU・USB・IWDG・送達期限、モータ変換、ゲイン、軸限界、制御WCETの認定 |
| F303 | 通常・単体電源・ロジック試験を分離、電源状態機械と停止経路 | productionConfigは空。ADC、GPIO、リセット分類、バス電圧・保護、独立遮断、プリチャージ等の現物確認 |
| 単軸/6軸Bench | 短時間パルス、停止優先、独立許可・送達監視、6軸共有CAN、監視Web | 生成mainの操作入力は未接続・許可false。物理入力元と独立許可/遮断の結線を決める必要あり。Pi/STM間の試運転操作通信契約は未定義。通常運転CANを流用しない |
| Pi | 明示操作、認定上限による手動速度、監視・記録・受信専用6軸 | 実機CAN IF/bitrate・速度/期限の実測採用、arm64、ブラウザ実操作、独立2物理バスでの正常起動。操作はloopback限定。LAN操作認証は別設計 |
| 全体 | 人工fixtureと実機設定を分離 | G0以降の立上げ、測定、独立レビュー、実機受入。実機採用は別承認 |

[実機設定・校正手順](../development/physical-calibration-plan.md) と [機体完成前試験](../development/preassembly-bench.md) を参照。現状は固定構成を埋めれば無条件に動く状態ではない。実機依存の認定を人工値で代替しない。別承認が必要な安全方針・閾値・通信契約は確定しない。

## Geminiへのレビュー指示

上記コード系列を対象に、既存仕様と実装を独立照合する。特に通常駆動の固定構成検証とfallback、独立停止判定・単位/符号、物理/人工ドメイン、ISRとCAN終端の競合、F303の電源有効化、BenchDebugの開始/停止/許可喪失、Web入力の旧セッション・鮮度・停止/切替の競合、2バス監視の由来、終了・記録の競合、試験の偽陽性を確認する。起動済みの入力元を仮定しない。重大度(P0/P1/P2)、対象ファイル/行、仕様ID、再現条件、影響、最小修正案、必要試験を示し、実装不備、未測定値、未決定設計を分離する。追加診断や抽象化より実機移行を阻害する欠陥を優先する。コード変更・通電・書込み・物理CAN・マージなしの読み取りレビューとする。

検証証拠: [最新統合系列の再検証](../verification/prehardware-review-refresh-20261213.md)。レビュー合格も実機運転許可ではない。
