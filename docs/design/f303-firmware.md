# F303 ファームウェア設計ガイド

F303 は電源基板で入力を監視し、プリチャージと主電源の出力要求を決め、結果を F446 に報告する。**要求を受け付けたこと、バス電圧が成立したこと、主電源が実際に導通したことは別**として読む。

保護条件は[電源基板仕様](../specs/boards/f303_power.md)、要求・応答と状態報告の形式は[電源 CAN 仕様](../specs/protocols/power_can2.md)が正本。以下のファイル名は `firmware/f303/balancing_f303/` を起点とする。

## 1. まずビルド構成を確認する

`Core/Src/main.c` がリセット要因を保存し、`balancing_f303_start()` を呼ぶ。構成の選択は `App/Src/balancing/power/F303InputBridge.cpp`、設定の定義は `App/Inc/balancing/power/F303Startup.hpp` にある。ベンチ用の二つの定義は併用できない。

| 構成 | 選択される設定 | 現在の境界 |
|---|---|---|
| 通常 | `productionConfig{}` | 空設定。能動出力、CAN、独立ウォッチドッグ（IWDG）は無効。 |
| LogicBench | `logicBenchConfig(...)` | 送信期限を明示して CAN を有効にする。能動出力と IWDG は無効。 |
| PowerBench | `powerBenchConfig()` | 自動投入を禁止する。現状は引数なしで空設定を基にするため、手動要求でも能動出力は許可されない。 |

## 2. 1 kHz 監視周期を追う

TIM2 の割り込みは周期を通知する。制御判断は割り込み内ではなく、メインループの `balancing_f303_poll()` で行う。以下は `App/Src/balancing/power/` の読み順。

| 順序 | 実装 | 責務 |
|---|---|---|
| 1 | `F303InputBridge.cpp` | ADC の DMA 半転送・転送完了時に 3 チャネルと DWT 時刻を保存。周期通知数、入力、観測時刻をまとめて取り出す。読出時刻で観測を新しく見せない。 |
| 2 | `F303CanCycle.cpp`、`F303CanPort.cpp` | 受信と停止要求を取り込み、周期処理へ渡す。 |
| 3 | `application.cpp`、`PowerMonitor.cpp` | 周期と時刻を確認し、観測の有効性、保護条件、バス電圧を評価。複数周期が溜まっても追いつき実行せず、停止を優先する。 |
| 4 | `PowerCan.cpp`、`PowerController.cpp` | 電源要求と観測から状態を更新し、送信候補を作る。 |
| 5 | `BoardIO.cpp`、`F303BoardGpio.cpp` | 出力許可を評価し、GPIO に適用する。適用失敗時は古い送信候補を破棄する。 |
| 6 | `F303CanCycle.cpp`、`F303Watchdog.cpp` | 送信直前に停止や完了条件を再確認する。IWDG 更新の可否は電源 ON ではなく、監視周期を正常に完了したかで判断する。 |

CAN 有効時の定期状態報告は 100 ms 周期で、監視周期とは異なる。周期通知のない間も送信中の監視や ADC 異常処理は進む。

## 3. 内部段階と外部状態を読み分ける

`PowerController::step()` の正常な投入経路を示す。表の出力は論理要求であり、端子の実測値ではない。

| 内部段階 | プリチャージ / 主電源 | 外部状態 | 見る条件 |
|---|---|---|---|
| Off | OFF / OFF | Off | 投入条件が成立するまで待つ |
| Charging | ON / OFF | Precharge | 電池とバスの電圧差が許容範囲で安定する |
| Overlap | ON / ON | Precharge | 電圧差を監視し、切替待機時間を満たす新しい観測を待つ |
| BusCheck | OFF / ON | Precharge | プリチャージ解除後の新しい観測でバス電圧と電圧差の安定を確認する |
| On | OFF / ON | On | 保護監視を続ける |
| Fault | OFF / OFF | Fault | 異常時の分岐。正常経路の次段ではない |

外部の `Precharge` に対応する内部段階は **3 つ**。BusCheck と On は出力要求が同じなので、要求だけでは確認完了を判別できない。V3 には独立した主電源導通の帰還がなく、[BUS READY の検証記録](../verification/f303-bus-ready-host.md)も無負荷での導通を保証しない。

## 4. 割り込みと GPIO の前後照合

`Core/Src/main.c` と `Core/Src/stm32f3xx_hal_msp.c` の優先度は、数値が小さい順に EXTI（0）、CAN RX0（1）、ADC / DMA（2）、TIM2（3）、CAN SCE（4）。実機の `BasepriGuard` は優先度 0 の停止入力を通したまま、ほかの割り込みと共有するデータを保護する。

`F303BoardGpio::apply()` は能動出力の許可を確認し、短い `PrimaskGuard` 区間で安全入力を照合してから、両 EN を BSRR へ一括で書く。直後に安全入力と ODR を読み返し、区間を抜けてから CAN 停止や周期欠落を含む許可条件を再確認する。不一致なら両出力を OFF にする。ODR は出力レジスタであり、電力経路の測定ではない。

## 5. 検証記録の入口

- 起動できないとき：[起動時の構成と順序](../verification/f303-runtime-startup-host.md)
- 応答と状態が一致しないとき：[CAN 周期](../verification/f303-can-cycle-host.md)と[アプリケーション](../verification/f303-application-host.md)
- 出力要求が取り消されたとき：[GPIO 適用時の競合](../verification/f303-gpio-commit-host.md)と[基板の回路照合](../verification/f303-board-gpio-host.md)

これらはホスト試験や設計照合の記録。実装基板での極性、ADC 校正、保護閾値、切替時間、IWDG 実時間の確認には代えられない。
