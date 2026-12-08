# BNO055非同期取得・姿勢フィルタ接続

仕様：BOARD-F446-001、CTRL-EST-001。Issue #27 バッチB。根拠：Bosch BST-BNO055-DS000-18 rev1.8, §§3.6, 3.8.1, 3.8.2.1、p.56、p.92（[データシート](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf)）。

## 当初の実装と検証（Gemini対応前）

I2cPortは固定18byteバッファと単一転送を所有し、HAL READYかつSR2 BUSY解除後だけHAL IT入口を呼ぶ。主ループで実測期限と終端通知を照合する。失敗・期限切れ後のバッファ再利用を禁止し、遅延通知は次の要求に使わない。HAL IT関数内部にもBUSY待機があるので、事前検査後のBUSY競合における実行時間は未保証。

Bno055はページ0・chip ID・SW revision 03.14以上を確認、CONFIG/ACCGYRO 0x05切替待ちを単調時計で管理する。単位をm/s²、rad/sとし、軸マップは既定値のみ許容。ページ1 INT_ENのACC/GYR DRDYを有効化し、ページ0 INT_STAのread-clearで両センサの新規性を確認する。加速度100 LSB/(m/s²)、ジャイロ900 LSB/(rad/s)の符号付き値を取得。前回バースト後のflushで残った通知を捨て、次の新規報告を待つ。時刻はflush要求開始の保守的な下限であり測定時刻そのものではない。ACC/GYRの同時性、読み出し中の更新やジッタは実測検証が必要で、検証済みの証拠窓設定がなければnewMeasurementProven=false。

ImuAttitudeSourceは既存C11の相補フィルタと静止バイアスを所有し、50ms未満の鮮度を元時刻で評価。静止証明がないと校正を開始しない。実機の既定値は転送期限・証拠窓・フィルタ未検証なのでI2C転送を開始しない。実機の独立静止証明は未接続。USER CODEにI2C1 IRQと主ループの入口を追加した。生成部分・.ioc・100kHz・ピンは変更していない。

ホスト試験：模擬HALでBUSY・NACK・タイムアウト・遅延完了・別ハンドル拒否、設定待機、旧SW拒否、DRDY片側・両側・flush、符号とSI換算、静止証明なし・重複校正・50ms鮮度、既定未設定を確認。CTest 25/25 PASS。実機I2C、IRQ優先度/処理時間、センサ実測間隔、静止・取付校正、ARM実クロスビルドは未検証（当初）。

## Gemini C3/C7/R6・制約1/2/12対応（基準master 47c2bf7）

- I2cPortは非駆動時の復旧でI2C1 IRQのみ停止、旧callback受理を無効化、必要に応じHAL_I2C_Master_Abort_IT、DeInit、RCC周辺リセット、Init、保留IRQ消去を実施。READYかつBUSY解除まで次転送を開始しない。Bno055は650 ms間隔で再試行し、再初期化前のサンプルを破棄。ARMING/BALANCINGでは復旧を開始しない。外部センサがSDAを保持する場合のGPIO SCLパルスは未実装。回路上のプルアップと実機固着を確認して別対応する。
- 初回650 ms POR待機は非ブロッキング。CONFIGモードで軸マップ0x24/符号0を書き戻して読み合わせる。旧FW（人工0x0311）は初期化し10 ms待機を挟む診断読み出しができる。DRDYによる新規性の証明がないので制御・静止校正には未使用。実機の旧FWでの新規性証明は残件。
- ImuAttitudeSourceは初期重力シードの不成立で永久停止しない。校正直後の同時刻と過去の観測を拒否。確立後の不良測定や長い更新途絶では即時姿勢無効、DISARMED/FAULTで再シードしバイアス保持。明示reset(true)でバイアス再校正。50 ms鮮度境界と既定未検証設定を維持。実機静止証明は未接続。
- 静止校正に検証済みジャイロノルム上限を追加。外乱・回転・独立静止証明喪失・サンプル間隔超過で積算を破棄、旧/重複時刻は再利用しない。実機閾値を設定せず、人工fixtureだけ更新。

試験: NACK/タイムアウト後の旧転送中断と再受付、遅延callback、BUSY継続と再初期化失敗、非駆動での再試行、POR待機、旧FW・非既定マップ、校正直後の重複・外乱・再シード・再校正、回転・衝撃による積算リセットを確認。統合済み#164/#165を含む最終CTest103/103 PASS。UBSan構成全103/103 PASS（job 60d7f5e0555c4e30）、CubeIDE管理Debug/Release/BenchDebug全クリーンビルド・ELF/排他シンボル検証PASS（job c31a8bb0808c4ef0）。仕様整合・Doxygen PASS（既知の日本語警告）。追加試験の初回はfixtureのIRQ回数を初期化し忘れ失敗、初期化修正後に合格。実機操作なし。実I2C復旧時間、電気的固着、センサ測定新規性、静止判定閾値の検証は残る。
