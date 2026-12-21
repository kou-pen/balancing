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
