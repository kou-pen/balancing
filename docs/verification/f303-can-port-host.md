# F303 電源CAN HALポート検証（2026-12-08）

対象：BOARD-F303-001、PROTO-PWR-001、Issue #102。実装 f6ca0af、試験 7b68adb。#136の入力検証用構成は変更せず、実機起動経路から未接続のHALポートを追加。

## 実装

| ファイル | 責務 |
|---|---|
| App/Inc/balancing/power/F303CanPort.hpp | HALポート公開API、周期受信と停止イベントのスナップショット |
| App/Src/balancing/power/F303CanPort.cpp | 完全一致フィルタ、FIFO0取得、Codec検証、受信欠落、送信受付 |
| tests/stubs_f303_can/stm32f3xx_hal.h | 模擬HALの最小宣言 |
| tests/test_f303_can_port.cpp | 受信・停止保持・送信受付の正常/異常境界 |

フィルタは拡張データ6 ID（F446/Pi ESTOP、OFF、ON）を32 bit Listの3バンクに格納。他11バンクを無効化。F303自身のESTOP、標準ID、RTRは通さない。ソフト側でも既存CodecでID/DLCを再検査。FIFO0最大3枚/呼出、周期バッチ最大8枚。バッチ満杯でも既知停止は独立記録する。ESTOPがOFFより優先。欠落はrx.lost、スナップショットは一度だけ消費。

送信はF303のPOWER_STATUS/POWER_RESULT/ESTOP候補のみ許容し、空メールボックスへ一枚ずつ投入。Busy時にソフトウェア蓄積しない。HAL受付をバス上の送信完了と扱わない。CAN開始やGPIO操作はクラスの責務に含めない。

## 試験

- CMake/CTest：98/98 PASS、job db9fbc69986b4a3d、終了0。模擬HALで全フィルタ値、無効化、設定失敗、停止中/自動再送有効時の拒否、FIFO取得境界、標準/RTR/不正DLC/自己反射/非対象ID拒否、バッチ超過後の既知停止保持、HAL受信エラー、FOV0、送信候補検証、Busy、bus-offを確認。
- CubeIDE Debug/Release：両0 errors/0 warnings、job 8db3772daf1146bd、終了0。新規F303CanPort.cppのコンパイル確認。起動経路未接続なのでリンク時の未参照セクション除去は正常。
- 直接ARM Debug/Release：job 6e4a07cf438c4294、終了0。
- 旧ARMリンクプローブ：job 2121ff26cc3849f8、終了0。試験専用ELFに既存RWX LOAD segment警告あり。
- 通常/UBSan全ホスト回帰：新規F303CanPortテストを含め全件PASS、job 48c6f4d5c9934b97、終了0、最終「ホスト試験：全件合格」。
- 仕様整合13/7/158/617 PASS、Doxygen job 7d21746db4e04db9 終了0（日本語言語警告のみ）、新規hpp/cppソースページを確認。

## 未検証・次の接続

CAN起動、実IRQ通知と排他、停止イベントによる即時物理遮断、周期スナップショットへの接続、送信期限・終端・取消、bus-off復旧、GPIO極性、IWDG、実時間・実機電源。停止イベントの記録は実物理遮断の成立を意味しない。フィルタ設定失敗時に呼出側はCANを開始してはならない。実機書き込み・通電・物理CAN送信は行っていない。T-F303-01〜06は未完了。

## Gemini F303-6対応（2026-12-08、Issue #154）

基準master 89d9e54。HALのRX_FOV0 sticky bitを周期受信欠落として記録後、当該ビットだけ消費する。captureの呼出側は既存のIRQ排他を維持。従来の試験は手動でErrorCodeを消去していたが、これを除去して修正前のFAIL（request b362589291174ef0）を再現。修正後は欠落を一回通知し、次の正常な受信バッチでrx.lostを解除する。BOF併発時はBOFを保持し、継続欠落扱いとする。既存の明示ON要求と保護条件は維持し、電源再投入を自動化しない。

対象試験1/1、CTest 102/102、対象UBSan 1/1（job 2d02518abc5e4ab9）、仕様整合/Doxygen合格。ARMクロスビルド・全通常/UBSanスクリプト・実機CAN/電源試験は今回未実施。その後のF303-9でBOF現在値とsticky履歴を分離し、自動再送・復帰を追加した（[送信終端検証](f303-can-tx-host.md)）。当時のBOF保持試験は新しい復帰契約に更新した。F446-R3は別対応。
