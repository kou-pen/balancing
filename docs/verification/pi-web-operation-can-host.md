# Pi Web明示操作の隔離CAN全経路検証（2026-12-08）

対象：BOARD-PI-001、PROTO-REMOTE-001、PROTO-PWR-001、Issue #110。試験コミット108279a656d7cd495c7eeb69159c002f6c477338、基準master db73551（#144）。製品コードの変更なし。

## 接続と受入条件

既存のtest_pi_full_operation.pyを拡張した。非root、loとカーネルvcan型vcanbaltestのみの隔離名前空間、loopback HTTP、Zenoh peerという既存境界を維持。monitor.launch.pyの受信・Web・mux・guardを起動し、試験ハーネスだけが操作候補と速度候補に別のros2_socketcan senderを接続する。Lifecycleサービスで両senderをconfigure/activateし、ROS候補を独立RAW CAN socketで受信した実フレームと照合する。製品Launchは受信専用のまま。

| HTTP操作 | CAN拡張ID | DLC |
|---|---|---:|
| POWER_ON | 0x0840C801 | 2 |
| POWER_OFF | 0x0440C802 | 2 |
| ARM | 0x0880C402 | 2 |
| DISARM | 0x0480C403 | 2 |
| CLEAR_FAULT | 0x0880C404 | 2 |
| SELECT_SOURCE | 0x0880C405 | 3 |
| ESTOP | 0x0004FC01 | 0 |

要求番号のbig-endianバイト、SELECT_SOURCEの操作元、拡張ID・RTR/error・DLC・一操作一フレームを検証。人工F303/F446報告・応答はRAW CANから送る。番号/種別違いは無視し、受理結果は電源・運転状態に読み替えない。鮮度不成立とUSB選択中のARM拒否、DISARMによるARM取消し、遅延応答拒否、状態失効時のPOWER_OFF/ESTOP、CLEAR_FAULT応答欠落時の期限超過・再送なしを検証。新規BALANCING報告後のHTTP速度→mux→guard→実vcan、重複/解放/失効、Launch正常終了も従来どおり検証する。

## 検証結果

- colcon 4/4 PASS、終了0（job e51e7d0676f446b0）。
- 隔離vcan 14試験群PASS、最終VCAN integration PASS、終了0（job f1a82e8ab5c4438b）。明示操作8送信（7種＋ARM再試行ではなく別の明示ARM）、速度1送信の独立観測を確認。実機送信なし。
- CTest 101/101、終了0（job c6bcaabcddcc4bfb）。
- 通常/UBSan全回帰：全件PASS、終了0（job ea1ee32d2851475c、最終「ホスト試験：全件合格」）。
- 仕様整合13/7/166/649 PASS。Doxygen job 0c6d5691f0b94760 終了0（既存の日本語言語警告のみ）。

## 保留

実ブラウザ操作、実F303/F446コードを使う3機器統合SIL、実機用送信許可・期限・物理CAN・実機駆動は未検証。今回の応答は人工fixtureであって基板の動作成立証明ではない。試験senderの送信を物理CANへ転用しない。
