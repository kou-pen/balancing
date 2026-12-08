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
