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

有効設定時の周辺開始は人工HALで試験したが、実機の能動電源・CAN・IWDGは未有効化。IWDG初期化中のタイマ滞留は正常周期として取り扱わない。実ADC周期・タイマ/割込み遅延、DC-DC入力/プリチャージ、校正・閾値・通信期限・LSI実時間、リセット原因分類、物理遮断、実機のCAN開始と送信完了は未検証。実機書込み・通電・物理CAN送信なし。T-F303-01〜06は未完了。実機パラメータを必要とする作業を保留し、Pi結合および3機器SILを優先する。

## Gemini F303-10対応（Issue #154）

基準master f1c03d6。IWDGのLSI同期中にTIM2が先行して周期通知を生成する構造を変更。ADC DMA待受、明示CAN開始、IWDG開始判断、TIM2 UPDATEクリア・開始の順にした。既定無効設定、開始失敗時OFF/停止、同一起動での再試行禁止は維持。TIM2開始に失敗した場合、開始済みIWDGは停止不能なので更新しない。模擬HALでIWDG初期化中に3 ms経過させ、TIM2が未開始であることを要求。旧実装FAIL（request 8e3fb44701fa4c49）、変更後全103/103 CTest PASS、対象UBSan 1/1 PASS。直接ARM Debug/Release終了0（job a871cc8a6d974ca6 / 642ef366f22f47f5）、リンク・ベクタ合格、Release text 24872 B。実機LSI起動時間・周期・IWDG期限の検証は未実施。全通常/UBSanスクリプトは今回未実施。
