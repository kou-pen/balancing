# F303 ロジック単体試験（48 V主電源未接続）

2026-12-10、Issue #102。48 V電源がない期間の準備。主電力経路・負荷・プリチャージ・回生の検証とは区別する。

## 試験用ビルド

通常のDebug/Releaseは空の実機設定を維持する。LogicBenchは直接ARMビルド専用の明示オプションで、既存F303ランタイムをCAN有効・能動出力無効・IWDG無効で起動する。ADC校正・DMA・TIM2の1 kHz処理は共通。電源閾値、換算係数、正常バッテリー接続判定を設定しない。POWER_ONを試験用に受理する機構や新規CAN IDは設けない。

~~~bash
# 人工検証で使った期限の例。実機用の確定値ではない。
python3 tools/build_f303_project.py --configuration LogicBench --logic-tx-deadline-ms 5
~~~

期限を省略するとビルドを拒否する。生成物は build/f303-cube-project/LogicBench/balancing_f303_logic_bench_DO_NOT_FLASH.elf。CubeIDEの既存2構成は変更しない。実機で用いる期限・給電・書込みは別途確認する。生成物の存在は書込み許可を意味しない。

## 現物確認・記録項目

[回路照合](../verification/f303-board-gpio-host.md) のピン・極性を基準に、現物の実装と配線を照合する。主電源・モータ・DC-DC負荷を切り離し、ロジック電源の正しい経路・電圧を回路図と現物で確認する。24 Vを3.3 V系へ直接印加しない。外部信号注入・強制レジスタ書込み・電源保護のバイパスは行わない。

| 確認項目 | 観測と期待 | 判定 |
|---|---|---|
| 起動・外部共振子 | リセット解除後、設計値HSE 16 MHz / SYSCLK 72 MHz。実測は測定器で確認 | 未実施 |
| ADC/DMA | PA0 IMON、PA1 VBAT、PA2 DRIVE_BUSの生値。未給電経路・無校正値は実電圧と区別 | 未実施 |
| 周期 | TIM2 1 kHz・CAN状態通知約100 ms。通信時刻の揺らぎと実制御周期を区別 | 未実施 |
| GPIO入力 | PB3/4はLow異常、PB7はHigh許可、PB9はHighブレーキ要求。実入力レベルを観測 | 未実施 |
| 出力 | PB5/PB6の両ENがLow。独立したハードウェア遮断・実MOSFET導通は別試験 | 未実施 |
| CAN | POWER_STATUSのOFF/FAULT、受信側で連番と周期を確認。ONは報告しない | 未実施 |
| 停止通知 | 物理ESTOP入力・CANのOFF/ESTOPに対し両ENがLowを維持。実電力遮断は未判定 | 未実施 |
| LED | FAULTの5 Hz点滅またはOFF消灯を状態と照合。ON常時点灯は期待しない | 未実施 |
| IWDG | 本ビルドでは起動しない。LSI実時間・独立停止条件の試験は別設定・別承認 | 保留 |

生ADCの確認は既存デバッグシンボル observed[0..2]、observedValid、observedUs、inputError を使用できる。観測の順はIMON/VBAT/DRIVE_BUS。デバッガ停止は無電力経路でのみ別承認の下で扱い、停止中の観測時刻や周期をリアルタイム性能の根拠にしない。新規診断CANは追加しない。Pi側の通常監視・rosbag2を既存のPOWER_STATUS受信に使う。Webから実機に送信する操作経路は未実装。

## ホスト検証

基準master dd39a9b。F303RuntimeConfigの明示期限のみを用いるlogicBenchConfigを追加。人工HALの1 kHz周期でCAN起動、周期状態通知、ON拒否、OFF/ESTOP、物理停止入力、ADC異常時の両EN Low、IWDG未開始・未更新を確認。出力Highを許す模擬BSRR経路を通らない。C ABIの通常構成は既定無効の既存試験を維持する。

通常CTest 110/110（build d125881d27dc4b09、test 265da28e0a3b45df）、UBSan CMake CTest 110/110（build 1d7e8158845a4731、test cc00ac1f5b6a42e2）。ARM Debug/Release/LogicBenchのリンク・ベクタ検査合格（68a4bf7601d14c8c、人工期限5 ms）。期限省略の終了コード2を確認。実機CAN・ADC・IWDG・書込み・通電は未実施。F446/Pi製品コード変更なし。実際の48 V電源試験は保留。

[基板仕様](../specs/boards/f303_power.md)、[実機TODO](../todo/f303.md)、[機体完成前試験](preassembly-bench.md)。

## ADC校正候補の算出（2026-12-13追補）

対象はBOARD-F303-001、電源校正準備（実測ADC検証）。実測のVBAT・DRIVE_BUS・IMONと計器値を対応付け、既存PowerMonitorConfigの3つのAdcCalibration（battery/driveBus/current）へ転記する候補だけを算出する。保護電圧・電流・過電流保持時間・観測期限・バスゼロ許容幅は自動決定しない。ロジック単体試験で測れない主電力経路の値は空欄のまま保留する。

~~~sh
cp tools/f303_adc_calibration.example.json adc-measured.json
# 別途承認された測定結果のみ入力する。空欄のままでは算出を拒否。
python3 tools/calibrate_f303_adc.py adc-measured.json --output adc-candidate.json
~~~

| 入力欄 | 内容 |
|---|---|
| battery / driveBus / current | VBAT / DRIVE_BUS / IMON。単位はV / V / A |
| minCount, maxCount | 使用を検討する生値範囲（12bit、0..4095）。測定根拠が必要。物理保護閾値とは別 |
| max_abs_error | 計器精度と必要な判定精度を考慮して指定する許容誤差（VまたはA） |
| fit | 校正係数の計算用。異なるcountの3点以上 |
| validation | 独立した検証用計測。異なるcountの3点以上、fitと証跡を共有しない |
| count, reference, evidence | 対応する生値、計器測定値、記録ID/条件等 |

両測定群が指定count範囲を覆う必要がある。最小二乗で count * scale + offset を求め、電圧の正係数・電流の符号付き非ゼロ係数、float32の係数と乗算・加算の丸め、両測定群の残差を確認する。validationを再フィットには使わない。範囲外への外挿・証跡重複・誤差超過・非有限値・係数ゼロは拒否する。既存出力は上書きせず、入力不備時には結果ファイルを生成しない。

出力は候補のminCount/maxCount/scale/offset、測定点と残差を含むJSON。PowerMonitorConfig_candidate.verifiedは常にfalse。未入力の安全設定を補完せず、productionConfigへ書き込まない。証跡の文字列照合は測定の独立性そのものの証明ではない。計器精度・ADCリファレンス・温度・給電・再現性・電流符号・負荷条件・実機保護条件をレビューしてから別途採用する。電池0Vを含む校正測定と、PowerMonitorが稼働時に要求する正の電池電圧は別条件。

試験：`python3 tests/test_f303_adc_calibration.py`。人工データのみ7/7（c201750ac0ac41b8）。負の電流係数、外挿、独立検証での誤差超過、退化・逆符号・不正count、float32誤差、未記入雛形と既存ファイルの保護を確認。実機のデータ収集・書込み・通電・保護条件の変更は未実施。

CMakeビルド終了0（job e21148d9ecfd409f）、CTest 111/111（f2dd33a7202442eb）、仕様整合/diff check PASS。追加の一時ホストプローブで、Python出力から生成したfloat32係数を実際のPowerMonitor.cppに渡し、3 count×3チャネルの9値が一致すること、未検証候補と指定範囲外の観測が拒否されることを確認（117dfbb08c5c4ed3、乗算加算の融合なし）。プローブの出力区切りを初回に誤ってエスケープしたため比較時に修正した。製品FW/ROSソース変更なし。今回の枝では通常/UBSan一括ホストスクリプトとARMクロスビルドを再実行していない（追加Pythonテスト単独・CTest全件を実行）。
