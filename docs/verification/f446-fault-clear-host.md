# F446 明示FAULT解除の統合（2026-12-08）

対象：BEHAV-001 MOTOR-154/155、BOARD-F446-001、PROTO-REMOTE-001、T-F446-04/T-VERIFY-18。基準master 5c9f607（#146）、実装 b40a7f3、試験 2065ae3。実機定数・CAN ID変更なし。

## 実装

従来のApplicationはCan2ServiceLink::takeCycleInputの解除許可を既定falseのまま使用していた。以下の三段階で既存の明示CLEAR_FAULTを接続する。

1. Application：新規単調な観測、実測周期差の成立（既存の6ms欠落境界を使用）、F303 ready、両バス非bus-off、観測故障なしを解除候補にする。同周期のDISARMを優先。
2. DriveExecution：構成成立・現在FAULT記録、観測故障なし、RS06全4軸のTx後の新規Reset確認、停止未完了なし、旧周期送信の全終端、FAULT発生以降の新規停止用C620ゼロの照合済み送信完了を要求する。ゼロの有効期限は既存の車輪送達監視期限を使用する。MotorPeriodicTxはqueueZeroの印をトークンの受付・終端に引き継ぎ、withdrawによる旧駆動の中止後も旧非ゼロの遅延Sentをゼロとみなさない。
3. ControlCycle：当該周期の状態推定、IMU・6軸・電源・校正・モデル・駆動上限の検証、独立機構安全、現周期異常なしを要求。RobotSequenceが一回だけ決定し、成功時もDISARMED・StopAll、履歴を保持。再運転は別ARM。受理応答だけでPiの状態報告を更新しない。

既定の未検証構成と実機停止専用構成では解除許可を成立させない。現行の能動駆動構成はホストSIL専用。新規数値の採用はなく、既存の期限を解除確認に使用する設計判断。確認できる条件の回復を判定するもので、総括ExternalFaultの物理的・数学的根本原因の全てが解消したことや実機停止を証明しない。再ARM時には独立した初期化・制御・駆動許可条件を適用する。車輪位置連続性喪失の原点復旧や実機向け設定は別作業。

## 検証

- CTest 102/102 PASS（最終実行 request、LastTest.log 12:40 JST）。初回はPiで拒否済みstampを再利用した試験入力が拒否された。新規stampを使用し再試験合格。
- 3機器SIL：電源異常から再投入後もRS06 Running報告中のCLEAR_FAULTを拒否、Reset報告が戻っても自動解除なし、新規明示要求でDISARMED・ゼロ、別中立入力・ARMでBALANCING。最後にESTOPで両基板停止要求。
- 周期送信：旧非ゼロの遅延Sent、未終端、受付前のFAULT境界、未来時刻、期限ちょうど、0期限、送信失敗を拒否。新規ゼロ終端のみ有効。
- 制御周期：推定欠落、機構未検証、電源不成立、停止未完了、同周期DISARMで拒否。同周期ARMを解除成功に流用しない。
- 通常/UBSan全回帰 全件PASS、終了0、job 967d960890ce415d。
- CubeIDE管理Debug/Release/BenchDebug、全構成0 errors/0 warnings、全Appソース・ARM ELF・モード別シンボル確認、終了0、job 754bf906c7b84267。Release text/data/bss 80076/2828/13400 B。
- Pi colcon 4/4、終了0、job ca962bf38b664639。隔離vcan最終VCAN integration PASS、終了0、job 87c5b08c0c504d8d。ROS/HTTPと3機器実コードの同時結合は未実施。

仕様整合13/7/168/650 PASS、Doxygen終了0（job 0482872038ea48d6、既存日本語言語警告のみ）。

実機通電・書込み・物理CAN送信なし。実機閾値・物理停止・実機非ゼロ出力接続の検証は保留。実機TODOを完了扱いしない。
