# STM32F303電源基板の設計仕様

**仕様ID:** BOARD-F303-001  
**基準日:** 2026-12-08 / F303設計10項目、F303-03をV3回路の観測能力に合わせて改訂（#142統合済み）。未検証値はTODOで追跡。

**適用状態:** 動作方針は確定。電源定格・実配線・実機保護は要確認。

F303は12Sバッテリーの主電源、プリチャージ、電源状態、非常停止の処理を担当する。メイン制御F446が停止しても、電源基板側の安全機構は独立して成立させる。

車輪用C620には、主電源からDC-DCで降圧した24 Vを供給する。DC-DCの入力上限、出力電流、熱・回生電圧への対応は採用型番と実測により確認する。

プリチャージ抵抗・MOSFETの突入電流とパルス定格は回路に基づいて確認。物理非常停止はMCUソフトウェアに依存しない遮断経路を持つ。

CAN2でPOWER_STATUSを100 ms周期に報告。POWER_ON、POWER_OFF、EMERGENCY_STOPはイベント処理。具体的なCAN IDとpayloadは[電源CAN仕様](../protocols/power_can2.md)に一元化。

F446は状態ONの報告をARMの前提とし、BALANCING中に500 ms報告が途絶えた場合はFAULTとする。復旧操作の基本順はPOWER_ON→CLEAR_FAULT→ARM。MOTOR-095（再起動後のFAULT復元）は保留。

## F303実装設計（2026-11-27、ユーザー承認済み10項目）

決定履歴：[Issue #102](https://github.com/kou-pen/balancing/issues/102)。下表は要求の正本であり、実機で成立した証拠ではない。

| 決定 | 採用した設計 |
|---|---|
| F303-01 A | 電源異常・CAN ESTOPはFAULT保持。異常解消後の明示POWER_ONでのみプリチャージから再開。新規CANコマンドは設けない。 |
| F303-02 A | VBATとDRIVE_BUSの絶対電圧差が許容範囲内に一定時間連続して成立したら完了。新規有効観測を使用し、充電期限到達時はFAULT。 |
| F303-03 改訂 | 充電完了後に主電源ON要求、検証済み切替待機、プリチャージOFF、解除後の新規有効観測によるバス正常条件の連続成立、ON報告の順。重複区間と解除後確認中はPRECHARGE報告。各段階の期限・異常で両出力OFF。無負荷でのMOSFET独立導通診断は必須にしない。実回路の重複導通許容は別途検証。 |
| F303-04 B | ハードウェア保護と物理ESTOPを優先。ソフトウェアでも状態別の過電圧・低電圧・持続過電流・ADC無効/失効を監視。温度はTPS異常通知。積算・熱推定・詳細診断なし。 |
| F303-05 B | タイマ駆動ADC＋DMA、1 kHz主制御周期、CAN受信IRQ、100 ms POWER_STATUS、RTOSなし。ADC完了時刻と周期評価時刻は共通DWT単調時計（µs）を使用し、SysTickの1ms量子化に依存しない。 |
| F303-06 B | ISRは周期・観測・受信記録と重大異常時のOFFのみ。ON/状態遷移はメインループで一元管理し、遮断ラッチとの競合を防ぐ。 |
| F303-07 B | PowerBoardCodec・ProtocolId・ProtocolPayload・CanTypesをF446と単一実装で共用。F303の送受信管理は専用で最小限。CAN v1のID・payloadを変更しない。 |
| F303-08 B | LED_STATUSはOFF消灯、PRECHARGE 2 Hz、ON常時点灯、FAULT 5 Hz（点滅デューティ50%）。状態と時刻で更新し、遅延待機なし。 |
| F303-09 B | C++17。application、PowerController、PowerMonitor、PowerCan、BoardIOの主要5機能。PowerControllerのみ状態を所有し、Controller/MonitorはHAL非依存。Inc/Src分離、不要なクラス・RTOS・動的確保なし。 |
| F303-10 B | 正常な制御周期完了でIWDG更新（正常なFAULT保持も含む）。異常/未判別リセット後はFAULTで起動し明示POWER_ON待ち。100 msは暫定であり未確定。 |

### 電源状態と復旧

通常のバッテリー接続時は初期出力OFFから開始し、設定・観測・保護条件が揃った後に自動プリチャージする。起動原因はHAL初期化前のRCC CSRを保存後に消去し、異常フラグがある場合や正常電池接続と区別できない場合は未判別として明示POWER_ONを待つ。POR/PDRフラグだけで電池再接続と電圧低下を区別できるとは限らないため、正常起動の自動投入は実機で判別可能と確認するまで有効化しない。物理非常停止はハードウェアで独立遮断し、ソフトウェアもOFF要求とする。物理停止解除時は、元の投入意図が残っている場合に限りプリチャージから自動復帰する。CAN OFFは投入意図を消去し、明示POWER_ONまたはバッテリー再接続まで保持。CAN ESTOPまたは電源異常ではFAULT保持し、物理停止解除だけで復帰しない。F446のCLEAR_FAULT/ARMは別操作。F446側MOTOR-095は引き続き保留。

| 論理状態 | プリチャージ要求 | 主電源要求 |
|---|---|---|
| OFF | OFF | OFF |
| PRECHARGE（充電） | ON | OFF |
| PRECHARGE（重複区間） | ON | ON |
| PRECHARGE（BUS CHECK） | OFF | ON |
| ON（BUS READY） | OFF | ON |
| FAULT | OFF | OFF |

BUS CHECKでは、プリチャージOFF要求を適用した周期より後の新規観測で、ON電圧範囲・VBATとの差・保護正常を確認する。連続成立時間はF303-02のstableUsを共用し、別の確認期限を設ける。電圧範囲/差の逸脱、保護異常、欠測または期限到達ではFAULT。重複区間の待機時間・期限とBUS CHECK期限は検証済み起動固定設定とし、既定は投入不可。ONは観測条件が成立したBUS READYであり、MOSFET導通の独立証明ではない。実負荷試験は必須。CAN ID・状態番号は変更しない。

ONとOFF/ESTOPが同周期ならESTOP、OFF、ONの順で扱う（複数イベントの集約はPowerCan/applicationの今後の責務）。既存FAULTを通常OFFで解除しない。FAULT中の明示POWER_ONは有効・鮮度内・保護正常な最新観測で受理する。同一周期に新規ADC完了を要求しないが、プリチャージ開始後の電圧差・切替待機・BUS CHECKの成立には従来どおり新規観測が必要。無効設定・観測不足のまま電源投入しない。DRIVE_BUSの微小負値は検証済み校正設定busZeroToleranceVの範囲内だけ0Vへ丸める。既定0Vは負値拒否、ONの低電圧保護は維持する。応答受理と実際のONは区別する。CAN OFFまたは物理非常停止を処理する周期は、遮断でバス電圧が下がり始めるため、ON中だけの電圧差上限とバス電圧下限を適用しない。過電流、過電圧、電池電圧範囲、ハードウェア異常、観測の無効は従来どおりFAULTとする。停止要求が出力適用の直前に届いて適用が拒否された場合も、他の異常がなければCAN非常停止扱いにせず、CAN OFFまたは物理非常停止のOFFとする。TPS異常、ADC異常、周期超過、CAN通信異常、CAN非常停止が重なる場合はFAULT。

### 発注版と回路境界

ユーザー提供 `balancing-power_Y9(1).zip` のGerber（2026-09-30 10:14生成）を発注版の基準とする。VM上の参照KiCadは `/home/dev-agent/workspace/balancing-power/v3/balancing-power-hierarchical/`、内部履歴 `419366a`（同日08:58）。部品ごとのピン・ネット集合は120部品中119一致し、J1機械固定パッドの未接続表記差を残す。J10座標・Gerberは不一致なので完全一致版とは扱わない。

| MCU信号 | ピン | 用途 |
|---|---|---|
| ADC_IMON / ADC_VBAT / ADC_DRIVE_BUS | PA0 / PA1 / PA2 | 電流・バッテリー・バス観測 |
| AUX_ADC4/5/1/2/3 | PA3〜PA7 | 拡張ADC |
| LED_STATUS | PA8 | 状態表示 |
| CAN_RX / CAN_TX | PA11 / PA12 | CAN |
| TPS_FLT_T_N / TPS_FLT_I_N | PB3 / PB4 | ハードウェア異常入力 |
| MCU_PRECHARGE_EN / MCU_MAIN_EN | PB5 / PB6 | 電源制御要求 |
| ESTOP_OK | PB7 | 物理非常停止 |
| BRAKE_ACTIVE | PB9 | ブレーキ状態 |

2026-12-08にV3回路を再照合した。11月21日PCBA用PCBのSHA256と現行参照PCBが一致し、GPIOの設計極性と外部抵抗、ADC名目換算、Y1=16 MHzを確認した。[回路照合とGPIO検証](../../verification/f303-board-gpio-host.md)を参照。ただし独立した主電源導通検出信号は存在せず、IMONは主電源経路のシャントを通る電流のみを観測する。ADC実測換算・有効範囲、保護閾値、観測期限、成立時間、充電・重複・バス確認期限、切替待機時間、IWDG実時間、実装基板でのGPIO極性・リセット中の遮断性能は未確定。回路・BOM・負荷・SOA・実測により確定するまで実機投入を許可しない。充電済みのバス電圧だけを主電源導通の根拠にしない。V3基板は維持する。外付けDC-DC入力の実容量・起動負荷・突入電流は未確認であり、プリチャージ抵抗/負荷の実測を経て定数を決める。独立導通確認要求の改訂理由・受入試験は[BUS READY検証](../../verification/f303-bus-ready-host.md)を参照。

実装・検証作業は[todo/f303.md](../../todo/f303.md)を参照。