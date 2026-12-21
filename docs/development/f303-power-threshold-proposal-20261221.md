# F303 電源保護値・タイミング案（2026-12-21、承認前の案）

状態: **案のみ。FW・設定・コードには反映していない。** 各値は利用者の承認と、記載の未確認事項の解消後にだけ採用する。出典は KiCad ネットリスト（`balancing-power.net`、2026-12-21 17:33）、同日の実機測定（LiPo接続・無負荷・J4取外し・USB-CAN）、リポジトリの設定構造体（`PowerMonitorConfig`、`PowerControllerConfig`）。

## 1. 回路から確定した定数

| 項目 | 内容 |
|---|---|
| VBAT観測（PA1） | `VBAT_FUSED` → R38 180 kΩ / R41 10 kΩ。分圧比19、C23 10 nF。ヒューズ（F1 60 A/58 V）の後ろ |
| DRIVE_BUS観測（PA2） | `DRIVE_BUS` → R39 180 kΩ / R42 10 kΩ。分圧比19、C22 10 nF |
| ADC名目 | 1 LSB = 3.3/4095×19 ≈ 15.31 mV。フルスケール約62.7 V（VDDA 3.3 V仮定。実VDDA未測定） |
| IMON（PA0） | TPS48111 IMON → R20 10 kΩ（GND）、R21 1 kΩ → ADC。換算はTIデータシート式（8.3.4）と実測が必要。未実施 |
| 電流検出 | R8（HOSRX3920 0.2 mΩ、0.5 %）、`VBAT_FUSED`〜`VBAT_SW_IN` |
| TVS | D1（VBAT_FUSED）、D2（DRIVE_BUS）＝5KP54A（逆スタンドオフ54 V） |
| TPS UVLO | R15 732 k / R16 24.9 k。データシートの閾値（約1.2 V、要確認）から約36 Vと推定（未確認） |
| ブレーキ | 24 V系（`+24V_MOTOR`）の過電圧を約25.8 Vで検出（公差約±1.5 %、未実測）。48 V側とは無関係 |

## 2. 実機測定（今日、無負荷）

- VBAT: テスター46.3 V、ADC 3015〜3019 count。DRIVE_BUS: テスター46.2 V、ADC 2993〜2996 count。0 Vは両方0 count。
- 暫定換算（2点のみ、採用不可）: VBAT 0.01535 V/count（名目比+0.26 %）、DRIVE_BUS 0.01543 V/count（名目比+0.78 %）。ADCチャネル間差は約0.5 %。
- プリチャージ（J5=100 Ω、無負荷）: 最初のサンプル（約50 ms後）で既に46 V。放電も数秒以内。
- 非常停止: メイン導通中の押下から10 ms以内にDRIVE_BUS 0。

## 3. 保護値の案（要承認）

| 項目 | 案 | 根拠 | 未確認 |
|---|---|---|---|
| minBatteryV | 37.0 V（3.08 V/セル） | TPSのUVLO推定（約36 V）より上でソフト保護を先に働かせる | セル数、放電終止電圧、UVLO実値 |
| maxBatteryV / maxBusV | 52.0 V | 12S満充電50.4 V＋約3 %。TVSスタンドオフ54 V未満 | **電池の種類（HV LiPoで4.35 V/セルなら52.2 V）** |
| minOnBusV | 34.0 V | 重負荷時の電圧降下を許容し、minBatteryVより低く | 負荷時の降下 |
| maxAbsCurrentA | **未決定** | ヒューズ60 A未満が上限。モーター（RS06×4、M3508×2、DC-DC）のピーク電流見積りが必要 | 負荷電流予算、IMON校正 |
| overcurrentHoldUs | 未決定（電流上限と一緒に決める） | | |
| observationMaxAgeUs | 5 ms | 1 kHz周期、ADC DMAの更新間隔の約5倍 | 実周期（実機で未測定） |
| busZeroToleranceV | 0.5 V | ADC 1 LSBが約15 mV、オフセット未校正の余裕 | ゼロ点の再現性 |

## 4. プリチャージのタイミング案（要承認）

| 項目 | 案 | 根拠 |
|---|---|---|
| maxVoltageDifferenceV | 2.0 V | ADCチャネル間差約0.33 V＋雑音。過大にならない範囲 |
| stableUs | 50 ms | 無負荷で到達が50 ms以内（上限の見積り） |
| prechargeTimeoutUs | 2 s | 100 Ω×負荷容量（要測定）の5時定数。負荷容量が決まれば短縮 |
| overlapSettleUs | 20 ms | 要検討。FETのゲート時定数（R 4.7 Ω＋ゲート電荷）は未測定 |
| overlapTimeoutUs | 200 ms | |
| busCheckTimeoutUs | 200 ms | |
| maxOnVoltageDifferenceV | 3.0 V | 0.2 mΩシャント＋FET電圧降下は60 Aでも約0.1 V未満。ADC差0.33 V＋余裕 |

## 5. 決める前に必要な情報

1. 電池の種類・セル数（通常LiPoか、HVか）。
2. 想定ピーク電流（RS06 4台、M3508 2台、DC-DC）と、突入電流の許容。
3. DC-DC入力容量（プリチャージ時間の決定に必要）。
4. IWDGタイムアウトとCAN送信期限（F303の設定値）。
5. IMON換算（TPS48111データシート式と実測）。
6. ADCの複数点校正（fitに3点以上、検証に3点以上）。

## 6. 採用の条件（案の運用）

- 上記は設定への転記前に、利用者が各値を承認する。
- 転記後に、ホスト試験と実機（無負荷→低負荷）で段階的に確認する。
- 保護値を試験のために緩めない。ADC校正が未確定の間は、PowerBenchの能動電源試験を、閾値の余裕を大きく取った条件でのみ行う。
