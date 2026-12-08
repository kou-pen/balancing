# F303 最終起動経路の検証（2026-12-08）

対象：BOARD-F303-001 F303-05/06/10、Issue #102。実装 8813b83、試験 7a20fef。#143統合後のレビュー版。

## 実装

F303Startup.hpp/.cppは起動固定設定と周辺開始を担当する。実機定数の正本は未確定なので、F303InputBridge.cppのruntimeConfigは空の既定値を維持する。ApplicationとGPIO許可は同じ設定から構築する。能動出力設定には検証済みController/Monitor設定とCAN/IWDG有効化・IWDG検証フラグが必要。数値の実機妥当性を証明するものではない。

当初（#144）の起動は両EN Low、CANフィルタ設定、ADC校正・DMA開始、明示設定時のみCAN開始、TIM2開始、最後にIWDG開始の順。Gemini F303-10対応後はIWDGとTIM2の順序を入れ替えた（下記）。失敗時はOFF要求と開始済み周辺停止を試み、ブリッジはハンドルを無効化して同一起動中の再試行を拒否する。IWDGは開始後停止不能で、失敗時に更新しない。HAL停止/DeInitの物理的成立は未検証。

各周期でBoardIOから実際に適用できた出力を局所変数に保存し、CAN送信とIWDG更新の直前に周期・GPIOモード/ODRを再確認。能動出力時は安全入力、停止ラッチ、ADC異常、CAN停止/未処理FIFO、IWDG開始状態も確認。正常なOFF/FAULT周期には物理停止解除やCAN送信成功を要求しない。IWDG更新失敗時はOFF要求、送信取消要求、以後の周期停止。既定ではCAN開始・送信、IWDG開始・更新、能動出力は発生しない。

## 検証

- CTest 101/101 PASS、終了0、job 38a7ce3744c04c24。新規実起動関数の模擬HAL試験で開始順序、フィルタ/校正/DMA/通知/CAN/TIM2/IWDG失敗時の停止、設定不足拒否、実Cブリッジの既定無効・再試行拒否・ADCエラー時OFFを検証。GPIOの適用後ODR/保留EXTI再確認も検証。
- CubeIDE Debug/Release、終了0、job 72fdfa67ca6142f8。
- 直接ARM Debug/Release、リンク・ベクタ・既定無効の静的検査、終了0、job 918c9dbab49d480e。Release Flash 24868 B。
- 通常/UBSan全ホスト回帰：全件PASS、終了0、job 9161a52ad81043b2、最終「ホスト試験：全件合格」。
- 仕様整合13/7/165/649 PASS。Doxygen job 3a488d32e16545b9 終了0（既存の日本語言語警告のみ）、新規hpp/cppソースページ確認。

## 保留

有効設定時の周辺開始は人工HALで試験したが、実機の能動電源・CAN・IWDGは未有効化。IWDG初期化中のタイマ滞留は正常周期として取り扱わない。実ADC周期・タイマ/割込み遅延、DC-DC入力/プリチャージ、校正・閾値・通信期限・LSI実時間、実機でのリセット原因分類の妥当性、物理遮断、実機のCAN開始と送信完了は未検証。実機書込み・通電・物理CAN送信なし。T-F303-01〜06は未完了。実機パラメータを必要とする作業を保留し、Pi結合および3機器SILを優先する。

## Gemini F303-10対応（Issue #154）

基準master f1c03d6。IWDGのLSI同期中にTIM2が先行して周期通知を生成する構造を変更。ADC DMA待受、明示CAN開始、IWDG開始判断、TIM2 UPDATEクリア・開始の順にした。既定無効設定、開始失敗時OFF/停止、同一起動での再試行禁止は維持。TIM2開始に失敗した場合、開始済みIWDGは停止不能なので更新しない。模擬HALでIWDG初期化中に3 ms経過させ、TIM2が未開始であることを要求。旧実装FAIL（request 8e3fb44701fa4c49）、変更後全103/103 CTest PASS、対象UBSan 1/1 PASS。直接ARM Debug/Release終了0（job a871cc8a6d974ca6 / 642ef366f22f47f5）、リンク・ベクタ合格、Release text 24872 B。実機LSI起動時間・周期・IWDG期限の検証は未実施。全通常/UBSanスクリプトは今回未実施。

## Gemini F303-3/4/5/7一括対応（Issue #154）

基準master cc8f1b4。F303の起動・異常遮断経路を一括修正した。実機パラメータと能動出力許可は変更しない。

- F303-3: F303CanCycleでFIFOを回収する2箇所に即時OFF接続を追加。IRQ側が受信イベントを拾わない場合でも、既知OFF/ESTOPを採取時に遮断要求し、停止イベントは次の論理周期に保持する。出力適用中の遅着停止を模擬し、同じ周期内で両EN相当の値がLowになることを確認。
- F303-4: ADC1_2 IRQをCube設定、MSP、ハンドラに接続。DMA完了時とpoll/能動出力適用直前にOVRを検査し、入力異常を記録してOFFにする。チャネル対応が崩れたDMAを再利用しない。ADC IRQがDMAより遅れる場合も人工OVRで即時OFFを確認。DMAを再同期して復帰する機構は別途必要。
- F303-5: NMI/HardFault/MemManage/BusFault/UsageFaultからGPIOBクロックが有効な場合にBRRを直接書き両EN Lowを要求。通常制御・HAL状態機械に依存しない。IRQ禁止とDSB後に従来の例外待機。CPU例外からの遮断は独立したハードウェア保護の代替ではない。
- F303-7: RCC CSR保存後にRMVFを発行し、起動時にApplicationをemplace。8種フラグの256組合せと設定候補を検証。未確認の正常電池接続パターンは設定せず異常/未判別起動を維持。POR/PDRだけではブラウンアウトとの識別ができない可能性があり、実機で確認できなければ自動投入を設定しない。

検証：CTest 103/103 PASS（最終ビルド job d31a763aff594d8a）、対象UBSan 3/3 PASS（CAN port/watchdog/runtime startup、job c200927d3c164965 と b7b674a43a8d4a33）。直接ARM Debug/Release終了0（job 62013a5db28e450e / 7d799f442f874595）、ADC1_2および5 CPU例外の強いシンボル・ベクタ照合とソース上の例外OFF経路検査を追加。Release text 26044 B。実機例外注入、逆アセンブリによるBRR命令の確認、ADC/IRQ実時間、実回路での遮断、全UBSanスクリプト、実機CANは未実施。F303-1/2/8/9等は別途対応（当時の残件）。

## Gemini F303-1・制約-9対応（Issue #154、基準master 593b67b）

ADC取得と制御周期の時刻をHAL_GetTickから共通DWT時計に変更。F446と同様に32bit CYCCNT差分を64bit積算し、SystemCoreClockでµsへ換算する。TIM2の1kHz TRGO・制御通知は変更しない。TIM2のUIFクリアとDMA割込みの競合を避けるため、レビューのTIM2周回方式ではなく既存F446で採用済みのDWT方式を選択。ADC時刻は取得IRQで記録し、主ループでの再刻印は行わない。時刻・観測のコピーはIRQ排他内。時計初期化失敗では周辺を開始せずOFFを維持。CAN送信期限やHAL内部の待機は従来のms時計を使用する。

FAULT中の明示POWER_ONは、最新観測が有効・鮮度内・保護正常なら受付可能。物理停止・ハード異常・無効設定・期限切れ・時刻逆行は従来通り拒否。開始前の観測でプリチャージの安定成立を進めない。自動投入条件・実機設定は変更しない。

模擬DWTではSysTick停止中の別々のADC/周期時刻、32bit周回、IRQマスク復元、SysTick遅延、時計起動拒否を確認。実ブリッジは既定OFF構成で試験。PowerControllerで鮮度内の同一観測による明示ON、期限等号・逆行・物理停止・保護不成立の拒否、旧観測での成立進行禁止を確認。最終CTest103/103 PASS、対象UBSan4/4 PASS（job 18f47e1ec3714fcd）、直接ARM Debug/Releaseリンク・ベクタPASS（job 4f3d1bffb5f24052 / 104508ee875e47ed、Release text 27036 B）。DWT実機動作・ADC採取/IRQ遅延・クロック誤差・デバッガ停止中の実時間・全UBSanスクリプトは未検証。CYCCNT一周未満の採取間隔が前提。ADC/DMA異常からの再同期は別件。
