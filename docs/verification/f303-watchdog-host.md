# F303 IWDG起動・周期完了更新の検証（2026-12-08）

対象：BOARD-F303-001（F303-10 B）、Issue #102。実装 5a90b35、試験 7aeee47。#139統合後のレビュー版。

## 実装

| ファイル | 責務 |
|---|---|
| App/Inc,Src/balancing/power/F303Watchdog.hpp/.cpp | RCC CSR保存、一回限りのIWDG起動判断、完了周期と再確認に基づく更新 |
| App/Src/balancing/power/F303InputBridge.cpp | ADC/TIM2起動後のIWDG判断、周期結果から更新入口を呼ぶ |
| Core/Src/main.c | HAL_Init前のリセット原因保存 |
| Core/Inc/stm32f3xx_hal_conf.h、Drivers内IWDG 2ファイル | STM32CubeF3公式HAL IWDGをコンパイル可能にする |

既定の固定設定は無効。実機期限は未確定なので分周・reloadを設定していない。明示開始には検証済み設定、ソフトウェア開始option byte、デバッグfreezeなし、IRQ有効を要求。HAL起動失敗後は再試行しない。HAL_Initは開始キーを先に発行するため、失敗時も実際に開始済みの可能性がある。option byteやデバッグ設定は書き換えない。

正常完了した新規周期だけを更新対象とする。FAULT保持も正常完了なら対象とし、CAN送信成功を要求しない。周期なし、欠落、出力適用失敗、時刻の重複/逆行、最終確認なし/拒否では更新しない。最終確認とHAL更新のみIRQ排他。HAL更新失敗は以後の更新を禁止する。ただし実際のCubeF3 HAL_Refreshはキーを書きHAL_OKを返すため、実カウンタreload成功を読み戻す検証ではない。

リセット原因はHAL_Init前の生値を保存するのみ。複数sticky flagを一つの原因と断定せず、消去も行わない。現行ApplicationはAbnormalOrUnknownの既定値を維持し、通常電池再接続の自動復帰判定は実回路・リセット履歴検証まで保留。既定mainはIWDG起動判断を呼ぶが設定無効、更新許可nullptr、実GPIO/CAN開始未接続。

## 公式HALの取り込み

STM32Cube_FW_F3_V1.11.6の導入済みSDKからIWDGの.c/.hのみ原本のまま取り込んだ。SHA256はSDKと一致（h: 6e4c1bd9c14d307aee3a59bb4bfc0ece82314da83b46a636df3444321bc0b568、c: f01db56b174769092e98505f8d341aacd283b5707ce126916103064e5ec33e2e）。.iocのIWDG自動初期化は未有効化。CubeMX再生成でHALモジュール定義が維持されるか未検証。

## 検証

- CTest 99/99、終了0、job 3d0b87218e0842fd。新規IWDG模擬HAL試験は未設定・未検証値・HW自動起動・debug freeze・IRQ禁止・HAL初期化失敗・実ApplicationのFAULT周期完了・周期欠落・重複/逆行・最終確認拒否・HAL更新失敗を検査。分周32/reload124は人工値。
- CubeIDE Debug/Release 0 errors / 0 warnings、終了0、job 4cd99731f67045d2。Flash（text+data）50044 / 22588 B。
- 直接ARM Debug/Release、IWDGシンボルと既定無効の静的確認、終了0、job 75ea5888e9a64b13。
- 通常/UBSan全ホスト回帰：全件PASS、終了0、job db816221022b4a87、最終「ホスト試験：全件合格」。
- 仕様整合13/7/161/637 PASS。Doxygen job 4568a6b1948e4327 終了0（既存の日本語言語警告のみ）、新規hpp/cppソースページ確認。

## 残作業

物理GPIO適用と即時遮断、実基板最終確認、LSI実周波数・IWDG時間、リセット中の電源OFF成立、電池再接続判定、実CAN開始と実機通信負荷、ADC実測定数。IWDGを開始する実機用設定は追加していない。実機書込み・通電・物理CAN送信なし。T-F303-01〜06は未完了。
