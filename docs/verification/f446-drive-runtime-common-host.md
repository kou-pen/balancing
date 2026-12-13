# F446 通常FWとSILの周期実行共通化（2026-12-08）

対象：BOARD-F446-001、BEHAV-001、T-F446-03/04/08〜10。基準master 779f834（#148）。ソース8b36326、試験5bedb74。

## 変更

通常FWのDriveRuntimeとホスト専用のDriveRuntimeは、従来からDriveExecutionの制御・状態遷移・送信調停を共有していたが、実行オブジェクトの結合、操作目標更新、周期処理後の状態反映、背景処理、終端配送が別実装だった。今回DriveExecution.hpp/.cppにDriveRuntimeExecutionを置き、これらを共用する。既存のMotorService/CanTxSchedulerの所有権は変更しない。初回結合後の差替えは禁止。駆動側の結果は呼出側に返し、通常FWには試験専用の結果保持領域を追加しない。

通常FWは空のDriveControlConfigと、既存の明示停止専用設定時に限る生成関数なしの結合を維持。ホスト側はtests/silの既存人工設定と生成関数を使用。制御アルゴリズム、状態遷移、CAN ID、周期、送達期限、実機安全条件は変更しない。数学プレビューのfixtureOnly制約も維持する。

## ソース境界

初期案では試験用の型を条件付きコンパイルで製品ソースへ移したが、全ホスト回帰の既存ソース境界検査で不合格（job d39c06ddd43740a4）。この案は破棄し、従来どおりのアダプタ分離・リンク選択を維持する構造に修正。静的検査は共通実行を呼ぶ構造へ更新するとともに、試験用型・マクロ・ヘッダ・生成関数のAppへの混入禁止を維持・拡張した。通常ARMバイナリにMotorFramePlan::compose、initializeDriveSil、driveSilObservationがリンクされないことも確認。

## 検証

- ソース境界、CTest 102/102（job 9b60a5f4e1de4b39）、通常/UBSan全回帰（job 78a3953480a44836）、全終了0。
- CubeIDE管理Debug/Release/BenchDebugの全Appソース・ARM ELF・モード別シンボル、全構成0 errors/0 warnings、終了0（job 05ba60f7ac744da9）。
- Pi colcon 4/4（job 52f8d930593343ed）。Piソースは変更なし。最終構成で隔離vcan 18試験群、Web/ROS/3機器実コードの結合、最終VCAN integration PASS、終了0（job e6500d46043f4263）。
- 既存通常停止専用の既定無効、SILの通常運転・故障注入・明示FAULT解除・別ARMを回帰確認。
- 仕様整合13/7/170/659 PASS、Doxygen job 1637ee25503c45b7 終了0（既存日本語言語警告のみ）。

## 残件

これは実機非ゼロ駆動の有効化ではない。実機用の校正・ゲイン・上限、独立機構安全判定、実機用生成境界は未接続。人工fixtureの許可を実機に昇格させず、実機依存作業として保留する。実機への書込み、通電、物理CAN送信なし。TODOの完了条件は変更しない。

## 2026-12-13追補：未結合の駆動経路をARM拒否側へ接続

BEHAV-001、BOARD-F446-001、T-F446-04。基準master 5cd4c15。DriveRuntimeExecution::stepの未結合分岐では停止送達のないCLEAR_FAULTを拒否していたが、上位のdriveLimitsVerifiedをそのままControlCycleへ渡していた。既存契約「未結合時は非駆動」に従い、この分岐ではdriveLimitsVerified=falseを強制する。観測・操作目標更新、既存の停止専用・SIL結合経路は変更しない。新規安全閾値・実機非ゼロ経路は追加しない。

既存stop_output --readinessに人工fixtureを追加。正常な6軸推定、検証済み数学設定、上位全interlock true、人工ARM確認、複数回ARM要求でもCAN未結合ならDISARMED/StopAll、ARMセッションなし、数学指令/フレームなし。修正前にDISARMED assertionが失敗することを実証（f9632b148d0e41f8）。修正後CTest110/110（837ef8a196244414）、UBSan CMake/CTest110/110（d5780f7f80774435）、変更TUをGNU++17 Cortex-M4 hard float -Os -Werrorでクロスコンパイル成功（2de55b46f00a4057）、仕様整合（42971af590ea4e4d）。全ARM ELFリンクおよびrun_host_tests.py一括はこの枝で未実施。実機書込み・CAN送信なし。
