# F303 CANと1 kHz周期の統合検証（2026-12-08）

対象：BOARD-F303-001（F303-05/06/07）、PROTO-PWR-001、Issue #102。実装 ea34a34、試験 b5cd49e。#137をmaster a2794e5へ統合後のレビュー版。

## 実装

| ファイル | 責務 |
|---|---|
| App/Inc,Src/balancing/power/F303CanCycle.hpp/.cpp | 受信スナップショットからApplicationを一度だけ呼び、適用成功と送信直前再確認後に候補を受付 |
| App/Inc,Src/balancing/power/F303CanPort.hpp/.cpp | 明示開始/通知・開始失敗時DeInit、FIFO残留によるON抑止、取消要求と受付制限 |
| App/Src/balancing/power/F303InputBridge.cpp | 生成済みCANハンドルを設定、HAL RX/エラーコールバックと周期入口を接続 |
| Core/Src/main.c / App/Inc/balancing_f303_bridge.h | 生成CANハンドルを既存起動APIに渡す |

IRQ排他はFIFO採取・スナップショット・送信受付境界のみ。Application全体はIRQを禁止しない。CANからの停止はESTOP優先で周期入力に反映。FIFO残留があれば当該周期と持越し先で受信欠落としてONを抑止する。出力適用失敗、周期異常、新規停止/未処理FIFO、送信許可コールバックなし/拒否の場合は送信候補を抑止し、既存メールボックスへの取消を要求。各候補の受付直前も再確認する。送信候補はESTOP→STATUS→応答の順、受付不可になれば残りを破棄する。当初は全候補の再生成なしだったが、Gemini F303-2対応では未送達の物理停止通知と最新状態に限り再生成する（[送信終端検証](f303-can-tx-host.md)）。旧操作応答は再発行しない。取消完了まで新規受付を拒否するが、既に送信されたフレームを取り消せるわけではない。

CAN開始APIは実装済みだが既定起動で呼ばない。既定mainではフィルタ設定のみ、出力適用/送信許可nullptr、電源制御出力およびIWDG未接続。GPIO適用時の物理停止ラッチ再確認は将来の実基板アダプタの責務。適用中到着の停止に対する模擬試験は送信抑止を検証するもので、即時の物理遮断を保証しない。

## 検証

- 最終コード ea34a34 のCubeIDE Debug/Release：0 errors / 0 warnings、終了0、job c0222cc574864200。Debug text 45712、data 12、bss 2344 B。Release text 20956、data 12、bss 2344 B。
- 直接ARM Debug/Release、ベクタと周期入口・CANコールバックの実リンク検査：終了0、job aeecaa2b602147e6。
- CTest：98/98 PASS、終了0、job 76e089a2cd354c56。既存ポート試験を統合経路まで拡張。通知失敗・開始タイムアウト/DeInit、周期通知なし、ON→PRECHARGE→ON、OFF/ESTOP、適用中停止による送信抑止、旧メールボックス取消完了前の受付拒否、周期欠落、適用/送信許可拒否、FIFO持越しON抑止を模擬HALで検査。試験校正は人工値。
- 通常/UBSan全ホスト回帰：最終コミット b5cd49e で全件PASS、job 2a558d65b6204799、終了0、最終「ホスト試験：全件合格」。先行試験もPASSしたが最終コードで再実行した。
- 仕様整合13/7/159/625 PASS。Doxygen job 227395d25022428c 終了0（既存の日本語言語警告のみ）、F303CanCycleの新規hpp/cppソースページを確認。

## 残作業と制約

実CANの開始は許可していない。HAL開始失敗時DeInitの実機成立、TX終端/期限/取消完了の監視、bus-off復旧、IRQとDMA実時間、GPIO極性・出力・即時物理停止、ADC実測定数、IWDGは未検証。実機への書込み・通電・物理CAN送信は行っていない。T-F303-01〜06は未完了。Driversは変更なし。
