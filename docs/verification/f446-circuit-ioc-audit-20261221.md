# F446回路図（KiCad）とCubeMX設定の照合（2026-12-21）

入力: 利用者提供の `blancing-curcuit.zip`（KiCad sch/pcb/net/BOM csv、2026-12-21受領）。ネットリスト（`.net`）を基準にし、`balancing_f446.ioc`・`Core/Inc/main.h` と照合した。**基板リビジョンは未確認。** 回路図は電気的に検証していない（実機での導通・電圧測定なし）。

## 回路図側の構成（ネットリスト）

- MCU は `U3`（STM32F446RETx）、CANトランシーバは `U1`（TJA1448AT/0Z、2ch）。**BOM csv では U1/U3 が逆**で、csvには電源IC（IC1/IC2）が載るがネットリストにはない。csvはネットリストと版が異なる可能性がある。
- **BNO055は基板上になく**、I2C（PB6=SCL、PB7=SDA）は外付けコネクタ（J4）へ出る。
- CAN1=PB8(RX)/PB9(TX)、CAN2=PB12(RX)/PB13(TX)。終端120 Ωはジャンパ式（CAN1/CAN2別）。STB1/STB2は抵抗経由でMCUのGPIOには未接続。
- USB-A はPB14/PB15（OTG_HS内蔵FS PHY）、USB-CはPA11/PA12。USB-A電源のMCU制御ピンは見当たらない。
- UART4=PC10/PC11、USART2=PA2(TX)/PA3(RX)、SWD=PA13/PA14（SWO=PB3）、PB4=`EMS`（J14.5）、BUZZER=PA15、BOOT0=スイッチ、LED_1〜5=PA4〜PA7・PC4、RGB LED=PC13/PC14/PC15。

## 食い違い（要確認）

| 項目 | 回路図（ネットリスト） | `.ioc` / `main.h` |
|---|---|---|
| RGB LED（B/G/R） | PC13 / PC14 / PC15 | PC1 / PC2 / PC3 |
| USART2_RX | PA3 | 未設定（PA3なし） |
| PA1 | 未接続 | USART2_RTS |
| PA9 / PA10 | 未接続 | USB_OTG_FS_VBUS / ID |

一致している項目: CAN1/2、I2C1、UART4、SWD/SWO、USB HS（PB14/15）、USB FS（PA11/12）、BUZZER、LED_1〜5、PB4（EMS）、BOOT0。

## 注意

- 食い違いのピンを `.ioc` のまま使うと、LED出力が別ピン（回路上は未接続）に出る。実害は小さいが、基板リビジョンが一致しているかの確認が必要。
- PB4の有効レベル（`EMS_OUT_N`）と、J14の接続先の仕様は未確認。
- USB-A電源の有効化方法（VBUSの給電経路）は回路図から確定できていない。

## 実機での照合結果（2026-12-21、LED点灯試験）

SWDでコアを停止し、GPIOレジスタを直接書いてLEDを点灯した（試験FWなし）。

- PC13/PC14/PC15をLow（回路図上のRGB点灯条件）にしても**何も点灯しなかった**（2回実施）。
- PC1/PC2/PC3（RGB）、PC4（LED_5）、PA4〜PA7（LED_1〜4）を**High**にして順に点灯し、利用者が「全部点灯した」と報告した。色の対応（PC1=青、PC2=緑、PC3=赤）の個別確認は未実施。

結論: 手元の基板のLEDは`.ioc`・`main.h`の割当（PC1〜3、アクティブHigh）と一致する。**提供された回路図（PC13〜15、共通アノードのアクティブLow）とは別リビジョン**で、回路図の他のピン割当（USART2_RX=PA3、PA9/PA10未接続など）も手元の基板には当てはまらない可能性がある。実機に合わせた設定の根拠には、回路図でなく`.ioc`と実測（導通・信号確認）を用いる。基板リビジョンの対応（回路図の版と基板の版）は利用者に確認が必要。
