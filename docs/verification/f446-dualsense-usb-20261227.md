# F446 USB DualSense 実機確認（2026-12-27）

対象はBOARD-F446-001／PROTO-PS5-001のUSB入力。Issue #233の一部で、モーター出力は対象外。

## 条件
- F446基板のJ7（USB-A）にDualSenseを有線接続。F446はUSB-C（J12）から給電、ST-LinkでSWD観測。
- FW: `BALANCING_F446_USB_BENCH` を定義した試験用ビルド。駆動、CAN指令、IWDG、IMUは未設定。
- 観測: SWDで`UsbHostSummary`、受信バッファ、USB入力の状態を約1秒間隔で読取り。

## 結果
| 項目 | 結果 |
|---|---|
| 列挙（054C:0CE6、interface 3、IN 0x84、64 byte） | PASS（候補値のまま） |
| 継続受信（不正レポート0、USBエラー0） | PASS |
| 左スティック上=0x00、下=0xFF（byte 2） | PASS |
| 右スティック左=0x00、右=0xFF（byte 3） | PASS |
| ○（byte 8 = 0x40）と0.5秒長押しの成立 | PASS |
| OPTIONS（byte 9 = 0x20）のビット | PASS |
| 抜去で切断状態、再挿入で受信再開 | PASS |

中央付近の生値は0x79〜0x85。

## CAN2を有効にしたビルドでの追加確認

同じ試験用ビルドにCAN2通信と操作入力の試験値（途絶100 ms、中立保持500 ms、上限1 m/s・1 rad/s、中立幅0.1、変化率1/s）を追加した。USB-CANとF303電源基板をF446のCAN2に接続し、F303の出力は投入していない。

| 項目 | 結果 |
|---|---|
| 状態配信（`0x0CC04C01`/`0x0CC04C09`、100 ms） | PASS |
| `SELECT_SOURCE`（USB）への応答`ALREADY_IN_STATE` | PASS |
| 左スティック上/下の受付値 +1.00/-1.00 m/s | PASS |
| 右スティック左/右の受付値 +1.00/-1.00 rad/s（反転後） | PASS |
| OPTIONS 1秒・○ 0.5秒の長押し成立 | PASS |
| F303の`POWER_STATUS`（FAULT）受信でF446がFAULT（`0x0008`） | PASS |
| F303の非常停止通知（`0x0004BC01`）でF446の異常に`0x0001`を追加 | PASS |
| CAN1の送信（起動後の送信完了・エラーなしをレジスタで確認） | 送信なし |

非常停止通知から異常フラグ反映の配信までは43 msだった（配信周期100 ms内の1回の観測）。

## 確認していないこと
- DISARMEDでのARM要求の拒否。OPTIONSを押した時点ではF303のFAULT受信でF446もFAULTだった。
- 速度・旋回の制御目標（姿勢制御中以外は0）。
- F303が今回の電池接続直後からFAULTを報告した原因。
- 長時間の受信、ハブ経由、他の個体・ファームウェア版のコントローラ。
- 試験用設定の時間値（途絶100 ms、ARM長押し1 s、DISARM 0.5 s）は製品値として未承認。
