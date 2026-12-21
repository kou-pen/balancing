# F446基板単体の起動確認（2026-12-21）

対象: F446基板単体（モーター・電池・ロボット本体は未接続）。SWD: STLINK-V3MINIE。USB-CAN `can0`（gs_usb、1 Mbit/s）。基準: master `5cd4c15`。Releaseは駆動出力無効・`productionRuntimeConfig`は空。

## 結果

| 項目 | 結果 |
|---|---|
| SWD接続 | STM32F446xx（Device ID 0x421、Rev A）、フラッシュ512 KB、ターゲット電圧3.26 V、RDP Level 0、書込み保護なし |
| 既存FW | 約97 KB、今回のRelease/BenchDebugと不一致（旧版と推定）。書込み前に全512 KBを読み出して保存 |
| ビルド | CubeIDE 1.19.0ヘッドレス Release・BenchDebug 0エラー/0警告。`verify_f446_build.py`でRelease/BenchDebug PASS（成果物検査のみ） |
| 書込み | 初回はホットプラグ接続で消去失敗。Under Reset（HWrst）で再試行し、書込み・検証成功（Release、93.43 KB） |
| 起動 | コア動作、PCはフラッシュ内、CFSR=0（フォールトなし） |
| クロック | HSE 16 MHz → PLL（M16/N336/P2）= 168 MHz、SYSCLK=PLL。APB1 42 MHz、APB2 84 MHz。HSE/PLL準備完了。設計どおり |
| IWDG | 未起動（設定が空のため。起動後の期限は未確認） |
| CAN送信 | 空設定のためCAN未起動で、15秒間フレーム0（期待どおり） |

## 未確認

CAN1/CAN2の実送受信、BNO055のI2C、USB Host（VBUS・DualSense）、IWDGの期限、周期のジッタ、実機設定、F303との結合。これらは有効な設定（実機の配線確認後）が必要。

## CAN2の実送受信（2026-12-21）

構成: F446基板単体＋USB-CAN `can0`（gs_usb、1 Mbit/s、通常モード）。CAN2（PB12=RX、PB13=TX、AF9）のみ接続。終端ジャンパは利用者申告で装着済み。F303・モーター・電池は未接続。試験は `tools/f446_can_bench/can2_bench.c`（レジスタ直書き、HSE 16 MHz直結、BTR=16 tq・サンプル87.5%）。製品FWの設定・コードは未変更。

| 項目 | 結果 |
|---|---|
| 送信 | 標準ID 0x123を100 msごとに送信。`can0`で6秒に60フレーム、カウンタ連番、データ `cnt LE32 + A5A5A5A5` |
| ACK | 送信要求数とTXOK数が同じ速度で増加（USB-CANがACK）。取消0、ESR=0 |
| バス状態 | `can0` ERROR-ACTIVE、berr-counter 0/0 |
| 受信 | `cansend can0 456#...` を5フレーム送り、F446の受信カウンタが+5、最終ID 0x456、DL=0x44332211（`11 22 33 44`）で一致 |
| ビットタイミング | 1 Mbit/s（HSE直結16 MHz、16 tq）で、エラーなく成立 |

CAN1: 利用者から実機確認済みとの申告あり（2026-12-21）。リポジトリのdocs・Git履歴（全ブランチ）には記録が見つからず、日付・構成・結果の記録が必要。本セッションでは未実施。

未確認: 本番クロック（168 MHz、APB1 42 MHz）でのビットタイミング、拡張ID・FIFO1、Bus-Off復帰、送信メールボックス3つの同時使用、負荷時の周期。試験FWはHSE直結の16 MHzで、本番の168 MHz設定とは別。
