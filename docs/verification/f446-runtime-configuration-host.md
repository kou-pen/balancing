# F446 通常FWの固定設定集約・起動境界

Issue #154。基準master 9f24ba0。2026-12-09。

## 変更

通常FWの起動時設定を App/Inc/balancing/app/F446RuntimeConfig.hpp の productionRuntimeConfig に集約した。制御数学・Application・モータ観測/CAN2フィルタ・IMU・USB Host/HID/基板・IWDGを同じ固定設定から参照する。I2cPortConfigをHAL非依存のヘッダへ分離した。SILの人工設定とBenchDebugの設定は独立のまま。製品設定は未有効化の既定値を維持する。

Application起動前に接続の不整合を確認する。CAN2自作通信の設定成立とフィルタ選択、停止専用送信とRS06割当、模擬電源要求の禁止、診断領域、USB Host/HID長・VBUS callback、IMUの部分設定、IWDG更新先の二重結合を検査する。個々の下位設定・HALハンドル・物理配線の検査は既存境界に残す。

通常mainはApplication→CAN→IMU→USB→TIM7→IWDGの順。IMU/USBが未有効化なら正常な未起動。明示設定で開始失敗したら通常周期へ進まない。USB HCDはmainの既存ハンドルを借用する。IMU C ABIの戻り値をこの起動契約へ変更した（低水準startImuObservationの戻り値は変更なし）。非ゼロ駆動経路は未接続。

## 検証

- 通常CTest 104/104、UBSan構成104/104。build 919bc06e6c8c4f8a / 8f0095d849854bc6。最終のUSB設定試験追加後も両構成で全104件合格。
- 既定設定の非駆動、CAN2設定不一致・停止設定不足・模擬電源要求拒否・IMU部分設定・USB部分設定/長さ/VBUS callback不整合・IWDG二重結合を試験。人工整合設定の通過も確認。USB実HCDの開始はこの試験で実行していない。
- F446 CubeIDE managed Debug/Release/BenchDebug clean-build、新規ARM ELF・モード排他シンボル検査 PASS (29f4b3a1d1e5413f)。通常構成にUSB起動入口がありBenchDebugにはないことを検査。SILの非ゼロ生成シンボルを製品へ持ち込まない。
- 仕様整合性検査、Doxygen、Git差分検査を実施。

## 残件

本変更は起動入口の集約で、全設定値の妥当性検査を一元化したわけではない。固定値の未検証理由の表示、IMUの独立静止証明・明示再校正、RS06 Type24報告設定、通常FWの非ゼロ生成、機構安全判定、EMS_OUT_N、操作元/原点リセットの導線は別途必要。USB Hostの物理VBUS/IRQ/HCD開始・列挙、IMU実機動作、制御最悪実行時間も未検証。製品の数値や機構情報は推測で追加していない。F303/Piソース変更なし。F303 ARM、colcon/vcanは再実行せず。実機への書込み・通電・駆動なし。
