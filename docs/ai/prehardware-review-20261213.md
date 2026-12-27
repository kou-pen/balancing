# 実機移行前の統合版・独立レビュー依頼（2026-12-13）

対象リポジトリ: kou-pen/balancing。対象ブランチ: integration/prehardware-20261213。比較元master: 5cd4c158f931e7b5c06dbd976d7129f9d7722d3d。実コード検証基準: d071cd51c2944dadaf9fd85de2aab89ec95fb29d（以降は検証文書更新）。レビュー開始時に `git rev-parse HEAD` と `git diff --stat 5cd4c15...HEAD` を記録する。VM worktree: /home/dev-admin/chatgpt-workspace/balancing-prehardware-integration。masterや他worktreeを変更しない。

[統合14PRのSHA・検証証拠](../verification/prehardware-integration-20261213.md)。#184以降の空間シミュレーター関連PR、および独立したモータ需要・力駆動シミュレーション枝はこの統合範囲外。個別のPRは未マージのまま維持。

## レビュー順序

| 対象 | 主な実装・試験の入口 | 確認 |
|---|---|---|
| 通常F446 | App/Src/balancing/app/application.cpp, DriveRuntime.cpp, DriveExecution.cpp, ControlCycle.cpp, RobotSequence.cpp | 500Hz周期、未結合/未認定ARM拒否、停止処理と生成異常の独立性、状態遷移・観測鮮度 |
| 制御とCAN | App/Src/balancing/control/, app/MotorCanLink.cpp, communication/can/MotorFramePlan.cpp, CanTxScheduler.cpp | 座標/トルク符号、250/500Hz、送信終端、フレーム生成境界、旧指令破棄 |
| F303 | firmware/f303/balancing_f303/App/Src/balancing/power/ | ADC単位・保護、電源状態、GPIO/例外、リセット分類、CAN終端 |
| Pi | raspberry_pi/src/balancing_can/src/CanReceiveNode.cpp, balancing_bringup/launch/monitor.launch.py | 停止専用操作、Web/ROS入力・期限・要求照合、物理送信境界 |
| 校正 | tools/analyze_six_axis_bench.py, calibrate_motor_conversion.py, calibrate_f303_adc.py, assemble_runtime_calibration.py | 軸順、符号、減速比二重適用、連続性、float32、入力SHA、未認定・未入力の扱い、質量モデルの仮定 |
| 結合試験 | tests/test_f446_can1_runtime.cpp, test_f446_stop_output.cpp, test_f446_sil_control_cycle.cpp, tests/sil/ | 人工fixtureと製品の分離、故障注入の成功条件、通常/停止/故障の再現、合格の過大評価 |

F446のApp相対パスは firmware/f446/balancing_f446/ 以下。仕様の正本は [AGENTS](../../AGENTS.md)、[ロードマップ](../todo/roadmap.md)、[仕様ID索引](../spec-index.md)、[運転仕様](../specs/behavior/robot_operation.md)。各試験は元の仕様IDに照合する。

## 実機非依存と要承認の区別

- 通常FW: F446RuntimeConfig.hpp の productionRuntimeConfig は空。DriveRuntime.cpp の bind は停止専用で、MotorFramePlan::compose は fixtureOnly を要求する。通常非ゼロ生成接続は未完成。校正値だけで完成とは扱わない。独立機構安全判定と実機用生成境界を別途設計・承認する。人工verifiedやfixtureOnly反転で代用しない。
- 6軸試運転: MotorBench.cpp は単軸、単CAN所有者。6軸同時非ゼロ用FWの許可方式、共有C620フレーム・二つのCAN所有者、異常時全軸停止、独立遮断、上限・実験条件は要設計/承認。既存単軸上限や仕様を無断で拡大しない。
- F303: ADC候補は未認定。電源保護値・リセット分類・物理遮断は実測と承認待ち。
- Pi: 統合版colcon/vcanは未実施。登録済みランナーは別worktree固定。既存環境のPASSを転用しない。

## Geminiへの依頼

上記統合コミットを実装と仕様から独立レビューしてください。特に、実機値を入れた後に初めて顕在化する論理欠陥、符号・単位・状態の不整合、コンパイル済みでも未接続の経路、停止処理・通信・ISR・電源の異常系、テストの偽陽性を優先。単なる未測定値・別承認の設計判断・実装不備を分類し、重大度、対象ファイル/行、仕様ID、再現条件、影響、最小修正案、必要試験を記載してください。追加診断・不要な抽象化を主目的にしないでください。レビューだけを行い、通電・書込み・物理CAN・コード変更・masterマージは行わないでください。レビュー結果は未実施試験と区別し、実機安全認定に読み替えないでください。
