# F303生成プロジェクト・入力HAL接続検証（2026-12-08）

対象：BOARD-F303-001、PROTO-PWR-001、Issue #102。実装 cc9d46f、ビルド検査 564e8ed。ユーザーがCubeMX 6.15.0 / CubeF3 V1.11.6で生成し、別作業ツリーからコピーしたCore/Drivers/.iocを取り込んだレビュー版。

## 設定と実装

| 項目 | 構成 |
|---|---|
| MCU | STM32F303CBT6、Flash 128 KiB、SRAM 32 KiB |
| クロック | HSE想定16 MHz /2 ×9、SYSCLK 72 MHz、APB1 36 MHz、ADC12 36 MHz |
| CAN | PA11/PA12、1 Mbps（2, 15TQ, 2TQ）、割り込みベクタ接続のみ、開始・送信なし |
| ADC1 | PA0/1/2を単端、3 rank、181.5 cycles、TIM2 TRGO、DMA1 Ch1 Circular、半語6要素 |
| TIM2 | PSC 71、ARR 999、1 kHz更新通知・TRGO |
| GPIO | PB9を入力に訂正。PB5/6は極性未確認につき暫定入力。PB3/4/7両エッジEXTI、PA3–7予備アナログ、ADC2未使用 |
| NVIC | EXTI 0、CAN RX0 1、DMA 2、TIM2 3、CAN TX/SCE 4（暫定） |
| C++ | App、GNU++17、HSE_VALUE=16000000U、F446の共用CANソース3本をIDEリンクで参照 |

main.cのUSER CODEでADC校正・DMA待受・TIM2開始とpollを接続。F303InputBridge.cppはDMA半転送/全転送で3値を採取し、HAL tickで時刻を保持。メインでIRQを排他してスナップショットを取得しApplicationへ渡す。時刻分解能1 ms、tick/IRQ遅延・DMA競合・ADC overrun検出・実時間は未検証。設定未検証の既定Application、出力適用nullptr、CAN未開始、IWDG未開始。EXTIはHALハンドラに接続したのみで、緊急遮断・極性の論理確定は未接続。PB5/6を入力にしただけでは実回路のOFFを保証しない。書込み・通電禁止。

.iocと生成Cの設定を手作業で対応させた。CubeMX GUIでの再生成、.mxproject再生成、再生成後メタデータ維持は未検証。元の作業ツリーの生成ファイルは変更していない。

## 検証

- `python3 tools/build_f303_project.py`：Debug/Releaseの生成Core/HAL・App・共有CANの直接ARMビルドとシンボル/ベクタ検査PASS（job 9711eb69fbdc42c7、終了0）。出力はbuild/f303-cube-project内のDO_NOT_FLASH名。
- `balancing-f303-build`：CubeIDE 1.19.0の専用ヘッドレスコマンドをユーザーが登録。Debug/Releaseとも0 errors / 0 warnings、終了0（job 71cd29dbce9048a7）。両objects.listでApp 6本・共通CAN 3本を確認。
- CTest 97/97 PASS（job b212c23d647f4c5f、終了0）。
- 通常/UBSan全ホスト回帰PASS（job 2234419f740a4726、終了0、最終「ホスト試験：全件合格」）。元のjob 35b997eed91644b6はworker再起動後exited_unknownとなったため再実行した。

- 仕様整合13/7/157/609 PASS。Doxygen（job 91119a1418ea4766、終了0、日本語言語警告のみ）とF303新規2ファイルのソースページを確認。

| CubeIDE | text | data | bss |
|---|---:|---:|---:|
| Debug | 39192 | 12 | 2192 |
| Release | 18604 | 12 | 2192 |

生成元のST HAL/CMSIS・startup等の空白は維持したため全生成ファイルのgit diff --checkには既存末尾空白が出る。自作App・修正したmain/MSP/IRQ/.ioc/.project/.cprojectの差分検査はPASS。生成ファイルを含むため大規模追加となるが制御論理コアは変更しない。

## 残件

GPIO極性と外部プル、主電源導通の独立確認、ADC校正/監視閾値、物理停止、CAN受信/送信、IWDG、実機用時間計測。T-F303-01〜06は未完了のまま。実機用ファームウェアの完成や動作の保証ではない。
