# F303 BUS READYへの状態遷移改訂（2026-12-08）

対象：BOARD-F303-001 F303-02/03/04/06、PROTO-PWR-001、Issue #102。実装 81cb105、試験 97468f5。#141の回路照合・OFF専用GPIOブランチを親とするレビュー版。実機操作なし。

## 改訂理由

V3の現行回路は独立したMOSFET導通帰還を持たず、IMONは主電源側シャントのみ観測する。無負荷での独立導通診断を通常電源投入の必須条件から外す。充電済みバス電圧やIMON=0は主電源導通の証明ではない。現行基板とプリチャージ回路を維持し、実負荷下で主電源経路を検証する。DRIVE_BUS上に大容量コンデンサを実装しない設計であり、J2から接続する外付けDC-DCの入力容量・突入電流・起動負荷が支配的になり得る。最終購入型番・実容量・起動特性は未確認。実機定数の推定採用はしない。回路根拠は[f303-board-gpio-host.md](f303-board-gpio-host.md)参照。

## 状態と実装

| 内部段階 | プリチャージ要求 | 主電源要求 | CAN状態 |
|---|---|---|---|
| Off | OFF | OFF | OFF |
| Charging | ON | OFF | PRECHARGE |
| Overlap | ON | ON | PRECHARGE |
| BusCheck | OFF | ON | PRECHARGE |
| On | OFF | ON | ON（BUS READY） |
| Fault | OFF | OFF | FAULT |

PowerControllerのみが状態を所有する。Chargingでは既存の絶対電圧差と新規観測による連続成立条件を維持。Overlapでは従来の期限に加えて検証済み切替待機時間を満たし、投入要求後の新規観測を得てからBusCheckへ移行。BusCheckは解除要求の周期より後の新規観測で連続成立を測定する。VBATとの差、MonitorのON電圧範囲、保護判定が正常であることが必要。電圧逸脱・保護異常・観測途絶・確認期限でFAULT、期限と成立が同時なら期限優先。stableUsを充電とバス確認に共用。overlapSettleUsとbusCheckTimeoutUsを明示設定とし、0や時間矛盾では投入不可。物理ESTOPのOFF/復帰意図、CAN OFF、CAN ESTOP、FAULT保持は従来どおり。ON後の保護は既存MonitorのON条件を維持する。

PowerMonitorはbusVoltageReadyをADC観測から導出する。CycleInputのmainConfirmedを削除し、ApplicationがMonitor結果を渡す。BoardIOはBusCheckの主電源のみON要求をPRECHARGE報告の有効な組として扱う。状態番号・CAN ID・payload・F446/Piコードは変更なし。#141のOFF専用HAL適用と未検証の既定Application、CAN開始なし、IWDG無効を維持するため、実機能動出力は有効化していない。

## 試験

- CTest 100/100、終了0、job 2f875c5a20d1466f。通常/UBSan全ホスト回帰、終了0、job 23b367ce16ab46de、最終「ホスト試験：全件合格」。
- Controller：切替待機中の同一観測、解除前観測の再使用禁止、解除後の連続成立、電圧逸脱・ON範囲不成立、期限優先、全4能動段階の停止/異常を検証。
- Monitor/BoardIO/Application/PowerCan/CAN HAL模擬/F303-F446 SIL：解除後もPRECHARGE報告を維持、F446のreadyはON報告後のみ、出力適用拒否で報告破棄、通常OFF/ESTOP/復帰と500ms報告途絶を確認。SILは論理fixtureで、DC-DCの物理モデルではない。
- CubeIDE Debug/Release 0 errors / 0 warnings、終了0、job 01caad61cc0b465b。Release Flash 23176 B。
- 直接ARM Debug/Release、リンク/ベクタ/既定OFF専用境界、終了0、job 83c344933267449d。
- 仕様整合13/7/163/642 PASS。Doxygen job 6d35df1e8af144d6 終了0（既存の日本語言語警告のみ）。

試験の電圧・待機・期限は人工値であり、実機設定に採用しない。

## 残作業

外付けDC-DC型番・起動負荷・入力突入電流、実際のプリチャージ抵抗とSOA、切替待機・確認期限・ADC校正/保護定数、実負荷下での主電源動作と遮断性能を確認。CAN開始、GPIO能動出力、IWDG有効化は別作業。実機書込み・通電・物理CAN送信なし。T-F303-01〜06は未完了。
