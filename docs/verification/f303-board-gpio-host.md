# F303 V3回路再照合・GPIO検証（2026-12-08）

対象：BOARD-F303-001（F303-03/04/06/08）、Issue #102。実装 a9ec51a、試験 66cc416。#140統合後のレビュー版。

## 回路の出典・版

Ubuntu-AI-dev-ooedo の /home/dev-agent/workspace/balancing-power/v3/balancing-power-hierarchical/ にルート・6枚の回路図とPCBが存在。内部履歴 .history のHEADは419366aで、02_hot_swap_control/04_mcu_analog/05_safety_estopとPCBの同コミットとの差分なし。現行PCB SHA256 c52a314fcbe8d9334c84bc9dfc279ab2ff5859b5050070fc4ff073b75abc4dc2 は11月21日PCBA準備の pcba-orders/power-top-20261121/POWER_ORDER_METADATA.json と一致。同ディレクトリ full.net は2026-11-21 17:40:46に上記V3ルート回路図からEeschemaで生成されたネットリスト。power-bom-all.csvで部品値を照合した。以前の9月30日発注Gerberとの差分は残る（BOARD-F303-001）。手実装・未実装部品を含め現物の一致を保証しない。回路図・PCBは変更していない。

## 設計上のGPIO

| MCU | 極性 | 回路根拠 |
|---|---|---|
| PB3 TPS_FLT_T_N | Lowで温度異常 | U1 FLT_T open-drain、R14 10k pullup、R10 4.7k直列 |
| PB4 TPS_FLT_I_N | Lowで過電流予告/異常 | U1 FLT_I open-drain、R13 10k pullup、R9 4.7k直列 |
| PB5 MCU_PRECHARGE_EN | Highで要求 | R46 10k pulldown、U7 2A→2Y→R11→U1 INP_G |
| PB6 MCU_MAIN_EN | Highで要求 | R45 10k pulldown、U7 1A→1Y→R12→U1 INP |
| PB7 ESTOP_OK | Highで許可 | J7閉ループ、R47/R43 1kずつ、R44 10k pulldown、C24 100n、U7両ANDのB入力 |
| PB9 BRAKE_ACTIVE | Highでブレーキ駆動要求 | U3 TLV3012B OUTからR29 10k/R30 20k分圧。同OUTがQ8ゲートを駆動する。実導通検出ではない |
| PA8 LED_STATUS | Highで点灯 | R34 1k→D4アノード、カソードGND |

U1 TPS48111LQDGXRQ1のINP/INP_G、FLT端子はTIデータシート https://www.ti.com/lit/ds/symlink/tps4811-q1.pdf Rev.E p.5,21 と整合。U7 74LVC2G08DCはハードウェアANDでMCU要求とESTOP_OKを組み合わせる。PB5/6のリセット中のLowは外部プルダウンによる設計上の期待であり、物理的な遮断成立・時間は要測定。Y1はCSTNE16M0VH3C000R0（16 MHzセラミック共振子）、PF0/PF1接続。16 MHz設定を回路資料でも確認。

## ADCの名目換算・成立確認の制約

| 観測 | 回路 | 名目換算（VDDA=3.3 V、12bit ADCの理想0〜4095近似） |
|---|---|---|
| PA1 VBAT | R38 180k / R41 10k、C23 10n | V=ADC電圧×19、約15.31 mV/count |
| PA2 DRIVE_BUS | R39 180k / R42 10k、C22 10n | 同上 |
| PA0 IMON | R8 0.2 mΩ、R22 RSET 100Ω、R20 RIMON 10k、R21 1k/C19 10n | TI式の0.9×RIMON/RSET=90、約18 mV/A、約44.77 mA/count（オフセット等無視） |

U1 IMONの式は同データシート8.3.4を参照。実VDDA、抵抗公差、IMONオフセットとADC範囲は未校正。IMON内部クランプは3.3V ADCの保護を保証しないので異常電圧時の入力保護も実機確認する。PB9分圧上端は5V系コンパレータ出力のため入力電圧範囲も確認する。換算値を実機保護設定へ投入していない。

主電源経路はVBAT_FUSED→R8→VBAT_SW_IN→Q1/Q2→MAIN_SRC→Q3/Q4→DRIVE_BUS。プリチャージ経路はVBAT_FUSED→J5外部抵抗→Q5/Q6→DRIVE_BUSでR8を迂回する。IMONでプリチャージ電流を直接監視できない。J5抵抗とFETの定格・実装状態は要確認。ネットリスト上、ゲート/導通の独立帰還はMCUに接続されていない。ADCバス電圧だけでは充電済み・無負荷で主電源が実際に導通したか識別不能。IMONも無負荷では導通証明にならない。F303-03の独立確認条件を満たせないため、mainConfirmed=false・powerPinsVerified=falseを維持する。既存仕様を無断で変更しない。

## 実装

F303BoardGpioはPB3/4/7/9入力を採取し、PB3/4/7のfalling EXTIで短いLowも次周期に保存して両ENをLowにする。保留中EXTIはPRから参照し消去はHALへ任せる。PB5/6はLowを書いてからoutput push-pullに切り替える。ON要求は無条件拒否し、OFF出力ラッチとMODERを確認後、LEDの論理点灯を適用。ODRの確認は実電源OFFの証明ではない。F303InputBridgeはGPIO入力とOFF専用適用を既存Applicationへ渡す。CAN開始/送信許可とIWDG有効化は引き続き未接続。BRAKE_ACTIVEは入力観測のみ。実機書込み・通電・物理CAN送信なし。

## 試験

- CTest 100/100 PASS、終了0、job 8e1bffe09579490c。新規模擬GPIOで入力極性・短い停止・保留EXTI・両EN同時Low・全ON要求拒否・出力モード異常・LEDを確認。
- CubeIDE Debug/Release両構成0 errors/0 warnings、終了0、job 02eb0b1114054d4e。
- 直接ARM Debug/Release・リンク/ベクタ・OFF専用境界の静的検査、終了0、job 7fec9b661e5a4915。
- 通常/UBSan全ホスト回帰：全件PASS、終了0、job a60f4451ad88403e、最終「ホスト試験：全件合格」。
- 仕様整合13/7/162/642 PASS。Doxygen job 5eb9ff49ac4c46aa 終了0（既存の日本語言語警告のみ）、新規hpp/cppソースページ確認。

## 残件

物理主電源成立確認方法の決定、実回路の遮断・重複導通・実装状態、ADC校正と保護定数、プリチャージ電流保護、実CAN・IWDG・実時間、CubeMX再生成維持。T-F303-01〜06は未完了。実機ONの有効化は行わない。
