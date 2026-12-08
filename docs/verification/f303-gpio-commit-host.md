# F303 GPIO出力適用・停止再確認（2026-12-08）

対象：BOARD-F303-001 F303-03/06/08、Issue #102。実装 bbff51c、試験 b2d6efb。#141・#142統合後のレビュー版。

## 実装

- F303BoardGpio::applyは既定で能動出力を拒否する。検証済みの固定許可、BoardIOの受理、GPIO出力モード、追加確認、現在の安全入力、未消費fallingラッチと保留EXTIを満たす場合のみON要求を適用する。模擬試験で許可を与えるが製品設定では与えない。
- PB5/PB6を単一BSRR書込みでset/resetする。書込み直後も同じ確認とODRを照合し、拒否時は両ENをLow要求する。IRQ排他はこの短い境界に限る。IRQ排他中も物理信号は変化し得るため実機の無過渡・導通/遮断成立を保証しない。
- F303InputBridgeはCAN停止または未処理FIFO、ADC異常、TIM2保留更新/周期滞留を能動出力の前後で確認する。EXTI、ADCエラー、タイマ滞留、採取済みCAN停止の各割込み経路で両ENをLow要求する。停止イベントはApplicationで消費し状態遷移する。適用中の新規停止による適用拒否は既存契約に従いFAULTとなる。通常周期で受理済みのCAN OFFは従来どおり。
- HAL初期化のError_HandlerでもGPIOBクロックが利用可能なら両ENをLow要求する。CPU例外や停止時の物理安全性は独立した回路保護・IWDG実機確認に依存する。
- 既定ApplicationとGPIO許可は未検証、CAN開始/送信許可なし、IWDG既定無効を維持。ON経路の実装と実機有効化を分離する。

## 検証

- CTest 100/100 PASS、終了0、job 87cbc419eb6a4e66。模擬レジスタで単一BSRRのset/reset、充電/重複/主電源のみ、既定禁止、許可なし、現在Low/ラッチ/保留EXTI、書込み後の停止、ODR不一致、IRQ状態復元、OFFの独立適用を検査。
- CubeIDE Debug/Release、終了0、job bf710dcd9afe49a1。直接ARM Debug/Releaseリンク・ベクタ・既定ON禁止検査、終了0、job c16612f43cea4273。
- 通常/UBSan全回帰：全件PASS、終了0、job 72339c17bdc04f84、最終「ホスト試験：全件合格」。
- 仕様整合13/7/164/646 PASS。Doxygen初回はcontextの@param不足で失敗（job 4a11d58368e94724）。コメント補足683c654後のjob 3b4b9f7b9c2d4fbcは終了0（既存の日本語言語警告のみ）。

## 保留

実測ADC換算・閾値、DC-DC起動特性とプリチャージ時間、IWDG/通信期限、基板実装状態・実負荷・安全遮断時間を確定しない。実機依存の作業は保留し、次の実機非依存タスクを優先する。実機書込み・通電・物理CAN送信なし。T-F303-01〜06は未完了。
