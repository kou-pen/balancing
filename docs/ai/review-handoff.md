# 独立レビュー引継ぎ — P0 固定脚長バランシング

2026-12-08。ユーザー指示：全体レビューはGeminiに依頼する。実機パラメータ・校正前の独立レビュー用入口。本書はレビュー結果でも実機運転許可でもない。実装レビュー基準はmasterの `6df06b664d95cf29aea7e98734199c83e4ccae7d`（#151統合後）。レビュー実施時には対象の `git rev-parse HEAD` を記録し、この基準以降に差分がある場合は対象範囲を明示する。

## 最新のレビュー対象（2026-12-13）

**[実機移行前・最新統合系列の独立レビュー依頼](prehardware-review-refresh-20261213.md)** を現在の入口とする。旧統合版からPR #220までの現行コードと認定・未接続の境界を照合する。[旧統合版レビュー依頼](prehardware-review-20261213.md) および以下のPR #182や初回レビューは過去の記録であり、最新対象ではない。

## レビュー対応後の入口

Geminiの初回レビューに対する対応履歴と残件の暫定棚卸しは[指摘対応表](gemini-review-status.md)を参照。以下は初回レビュー時点の入口・範囲を基礎とし、最新の証拠は対応表と現行コードで確認する。

## 2026-12-11追加レビュー対象：PR #182（未マージ）

**今回の依頼は [PR #182独立レビュー依頼](pr182-review.md) を入口とする。** 最新のコード対象・比較基準・レビュー観点・報告先を記載。再検証は[レビュー前検証記録](../verification/pr182-review-checkpoint.md)。過去のGeminiレビュー対応済み事項と今回の未レビュー差分を区別する。

CAD六節リンク候補、LQR設計Web、ゲイン補間、ガスばね補償、感度試験、通常StateEstimatorとの接続SIL、非駆動DWT計測候補を追加。レビュー対象はPR #182のHEADを明記し、masterだけをレビューして追加差分を見落とさないこと。

| 入口 | 確認事項 |
|---|---|
| [Web設計モデル](../research/simulation-web.md) | 質量配分、慣性行列、座標・入力符号、平衡点、離散化 |
| [ゲインスケジュール](../research/gain-scheduling-web.md) | 近似誤差指標、float32、脚指令保持、遅延評価、P1との境界 |
| [軽量化方針](../research/f446-computation-optimization.md) | 幾何式、LUT精度、計測と推定の区別 |
| [統合候補と最新試験](../research/sixbar-integration-candidate.md) | 通常LegKinematics/StateEstimatorでの明示モデル選択、fixtureOnly維持、ARM診断、閉ループSIL、DWT独立ELF |

設定・校正の実施順、設定先、記録欄、数値設定だけでは解決しない残件は[実機設定・校正の作業順](../development/physical-calibration-plan.md)に集約した。実機の各欄は未測定。

以下の初回レビュー時点の記録と区別する。候補の数値試験は物理認定ではない。特に車輪エンコーダの相対角と一般化座標、左右合計トルクの符号、車体重心・慣性の仮定、ばね支持力と実軸飽和の整合、固定脚長拘束、試験における人工verifiedの分離を独立照合すること。現時点では通常実機起動設定に候補を採用しておらず、校正・実機K_300・物理安全・通常非ゼロ出力・可変脚長は未完。

## 読む順序と正本

| 順 | 参照 | 確認すること |
|---:|---|---|
| 1 | [AGENTS.md](../../AGENTS.md) / [開発ロードマップ](../todo/roadmap.md) | 承認境界、P0優先、保留事項 |
| 2 | [全体構成](../architecture.md) / [処理順](../diagrams.md) / [フォルダ別コード](../design/public-api.md) | 実際の呼び出しと所有者 |
| 3 | [仕様ID索引](../spec-index.md) / [CAN ID表](../can-id-table.md) | 仕様の正本はspecs/、CAN payloadはspecs/protocols/ |
| 4 | [F446仕様](../specs/boards/f446_control.md) / [F303仕様](../specs/boards/f303_power.md) / [Pi仕様](../specs/boards/pi.md) / [運転仕様](../specs/behavior/robot_operation.md) | 状態・保護・通信契約 |
| 5 | [検証一覧](../verification/index.md) / [統合実機TODO](../todo/verification.md) | ホスト、ARMビルド、実機の証拠の区別 |

履歴付きの検証記録は当時の事実として維持する。過去の未接続記述を現在の挙動の根拠にせず、現行ソースと当該コミットの証拠を突き合わせる。生成Core/Driversは自作Appと区別するが、main.c、割込み、起動境界、HALの呼出しはレビュー対象。

## 入口と重点確認範囲

| 対象 | リポジトリ内の入口 | 注目点 |
|---|---|---|
| F446 | firmware/f446/balancing_f446/Core/Src/main.c → App/Src/balancing/app/application.cpp → DriveRuntime.cpp / DriveExecution.cpp → ControlCycle.cpp | 500 Hz周期、状態推定・LQR/VMC、ARM・FAULT、停止と旧TXの競合 |
| F446 CAN/IMU/USB | 同App/Src/balancing/device/、communication/、app/MotorCanLink.cpp | 6軸の鮮度・独立送達監視、3メールボックス、時刻、IWDG、USB |
| F303 | firmware/f303/balancing_f303/Core/Src/main.c → App/Src/balancing/power/F303InputBridge.cpp / F303Startup.cpp → application.cpp / PowerController.cpp / PowerMonitor.cpp | 1 kHz、ADC DMA、BUS READY、GPIO/EXTI、CAN/IWDGの終端・競合 |
| Pi | raspberry_pi/src/balancing_bringup/launch/monitor.launch.py、balancing_can/src/CanReceiveNode.cpp、PeerState.cpp、OperationGate.cpp、MotionCandidate.cpp、balancing_web/balancing_web/monitor.py | ROS時刻と単調時計、操作/応答、Web入力失効、送信・起動・停止・権限 |
| 統合試験 | tests/test_f446_can1_runtime.cpp、tests/pi_three_peer_fixture.py、tests/test_pi_full_operation.py、tests/test_f303_runtime_startup.cpp | 人工fixtureであること、実コードの応答、試験と製品の分離 |

## 実機設定直前の境界と残作業

ホスト側の制御数学、モータ送信、電源状態機械、Web/ROS/CAN・3機器SILは結合済み。**実機用経路の接続が全て済み、数値を埋めるだけになったとは主張しない。** 次の項目は実機設定と有効化設計を分けて扱う。現段階で人工値を実機設定へ転記しない。

| 対象 | 設定・校正対象と正本 | 設定以外の有効化残件 |
|---|---|---|
| F446 | DriveControlConfig / StateEstimatorConfig / BalanceControlConfig / MotorCommandConfig。CAD六節リンク、組立分岐、原点、方向、減速比、4関節のJointRange（校正済み軸角座標での上下限・実機余裕）、車輪半径、質量・慣性、K_300、PD/PI、力・電流・トルク上限、ARM/TX期限。詳細は[制御TODO](../todo/control.md) | 通常DriveRuntime::configurationは空、生成関数を渡さず停止専用。関節範囲の拒否側評価は#151で統合済み。機構干渉・停止余裕などを含む独立機構安全判定、検証済み実機用フレーム生成境界、通常ARM/非ゼロ送信、USB/IMU/監視の実機設定結合は未完。fixtureOnlyを単に反転しない |
| F303 | F303InputBridge.cppのF303RuntimeConfig、PowerConfig（電圧差、安定・プリチャージ・重複・バス確認時間）、PowerMonitorConfig（ADC 3ch scale/offset/有効範囲、電圧・電流保護）、F303WatchdogConfig、CAN終端期限。詳細は[F303 TODO](../todo/f303.md) | resetCauseはAbnormalOrUnknown既定、リセット原因分類未確定。main.cはHAL_Init前にF303Watchdog::captureResetFlagsでRCC->CSRを保存するが、sticky flagを理由に自動投入へ分類しない。#161/#169でRCC stickyフラグ消去・Application遅延構築・設定注入を実装済み。実機batteryResetFlagsは未設定。通常バッテリー接続と瞬断・異常リセットを区別できる実機根拠が残る（F303-10）。GPIO極性・ADC/DMA実時間・独立遮断・プリチャージ負荷・CAN/IWDG実開始の検証が必要。BUS READYは主FET導通証明ではない |
| Pi | can_interface、実CANアダプタとbitrate、状態/応答/速度期限、速度・Yaw倍率、操作権限、入力セッション、実Piの構成 | 通常監視は受信専用。隔離試験でしかsender・Web操作を起動しない。実機送信有効化とLAN操作の認証・アクセス制御、滞留/QoS・切断時停止の方針を承認してから接続 |
| 全体 | [実機立ち上げチェックリスト](../todo/verification.md) のG0以降。回路・配線・機構・支持治具・独立非常停止・測定ログ | 実機許可は別承認。P0の実機受入チェック欄は未完了 |

実機依存値が必要な処理や安全方針の決定は保留。レビューで、値未確定でも修正できる欠陥と、実機測定・設計承認が先に必要な事項を分類する。

## レビュー依頼（Geminiにそのまま渡す指示）

このリポジトリのP0固定脚長バランシングの実装を独立レビューしてください。AGENTS.mdと仕様を読み、上の入口から実コード・試験・検証記録を照合し、仕様違反、制御数学/符号、時刻・鮮度、状態機械、ISR/並行処理、通信・送信終端、電源・停止、Web/ROS境界、誤ったホスト試験の成功条件を重点的に調べてください。一般論や新規機能の提案より、現在のP0で実際に起こり得る欠陥を優先してください。実機の値は推定で設定せず、ホストPASSと実機安全性を分けてください。指摘は重大度（P0/P1/P2）、ファイルと行番号、仕様ID、再現条件、実際の影響、最小修正案、必要な試験、実機依存の有無を付けてください。レビューのみで、コード変更、通電、書込み、物理CAN送信、マージは行わないでください。

## 証拠・再現

- [F446周期実行共通化](../verification/f446-drive-runtime-common-host.md)：通常/UBSan、ARM Debug/Release/BenchDebug、CTest 102/102。
- [F303起動](../verification/f303-runtime-startup-host.md)：ARM Debug/Releaseと人工HAL。
- [Web/ROS/3機器SIL](../verification/pi-three-peer-vcan-host.md) と [Pi一括起動](../verification/pi-runtime-launch-host.md)：colcon 4/4、最終隔離vcan 19試験群、実コードの模擬応答。
- [FAULT解除](../verification/f446-fault-clear-host.md)：停止未確認時拒否、明示解除と別ARM。
- [関節範囲評価](../verification/f446-joint-range-host.md)：現在角の範囲確認と拒否側合成。範囲内でもSafeを生成しない。#151のPR記録ではCTest 102/102、通常/UBSan、ARM 3構成、colcon 4/4、隔離vcan 19試験群が合格。統合後master `2cd4dc14cabc690539d89de14c8967c16cedaff4` をBalancing VMで再確認し、CMake構成・ビルド、CTest 102/102、仕様整合（13/7/173/663）、通常/UBSan全ホスト試験、Doxygen生成は終了0（2026-12-08、通常/UBSan job `b92a69bb92804e70`、CTest request `f46c51f97742489f`）。ARM・colcon・隔離vcanは#151のPR時点の証拠であり、今回の再実行ではない。物理的な機構干渉、停止余裕、校正値はレビュー/実機確認が必要。

ホスト試験は `cmake -S . -B build/host-cmake`、`cmake --build build/host-cmake -j 6`、`cmake --build build/host-cmake --target test`、`python3 tools/run_host_tests.py`。文書は `python3 tools/validate_specs.py`、`doxygen Doxyfile`。Piは登録済みの `balancing-pi-build` と `balancing-vcan-test`（詳細：[隔離手順](../development/pi-vcan-test.md)）。物理インターフェースでは実行しない。試験結果は対象SHA・環境と共に記録し、過去の合格を現行コードに無条件で転用しない。

## 終了判断

PR #182追加差分に対するGeminiの独立レビューは未実施。過去のレビューと対応履歴は上記の指摘対応表を参照する。指摘をユーザーが確認して、非実機依存の修正を必要に応じて行う。設定値の根拠、実機有効化設計、安全条件・物理停止を別途承認してから校正へ移る。レビュー合格だけで実機非ゼロ駆動を許可しない。
