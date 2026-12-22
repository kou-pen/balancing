# F446 ファームウェア設計ガイド

STM32F446 メイン制御基板のファームウェア（`firmware/f446/balancing_f446/`）を、**現在のソースコードどおりに**一冊で説明します。過去の移行経緯は扱いません（必要な場合は [検証記録](../verification/index.md) を参照）。

| この文書で扱うこと | 別の文書 |
|---|---|
| フォルダ構成、通常FW/試運転FWの違い、1周期の責務分担、データ所有権、CAN送受信、操作入力、停止と FAULT 解除の実装 | 数式 → [制御理論と実装の対応](../software-core.md) ／ 時系列図 → [処理順序](../diagrams.md) ／ 全ファイル一覧 → [フォルダ別コード案内](public-api.md) |

---

## 1. フォルダ構成と依存の向き

```text
firmware/f446/balancing_f446/
├─ Core/              CubeMX生成（main.c・stm32f4xx_it.c・HAL初期化）。移動・手編集しない（USER CODE部のみ）
├─ Drivers/           STM32 HAL / CMSIS
├─ Middlewares/       ST USB Host ライブラリ
└─ App/               自作 C++17
   ├─ Inc/balancing_*_bridge.h   生成Cコード → C++ の入口（C ABI）
   ├─ Inc/balancing/...          宣言（Src と同じフォルダ階層）
   └─ Src/balancing/
      ├─ app/                    周期実行・運転状態・サービス（Application, DriveExecution, ControlCycle, RobotSequence …）
      ├─ control/filter/         姿勢フィルタ（ImuAttitudeSource）
      ├─ control/estimator/      脚運動学・車輪オドメトリ・状態推定
      ├─ control/controller/     LQR/VMC（BalanceControl）・モータ指令換算（MotorCommand）
      ├─ communication/          RS06 / C620 Codec
      ├─ communication/can/      CanPort・CanRouter・CanTxScheduler・自作CAN2 Codec・MotorFramePlan
      ├─ communication/usb/      DualSense HID 復号
      ├─ device/                 HAL接続・機器1台単位（CAN起動・BNO055・USB Host・IWDG・LED）
      ├─ bench/                  試運転FW専用（MotorBench・SixAxisBench・ベンチランタイム）
      └─ (Inc のみ) core/        StateMachine テンプレート
```

<pre class="mermaid">
flowchart TB
    CORE["Core/ (main.c, IRQ)"] --> BRIDGE["App/Inc/*_bridge.h (C ABI)"]
    BRIDGE --> APP["app/"]
    BRIDGE --> DEV["device/"]
    APP --> CTRL["control/ (HAL非依存)"]
    APP --> COMM["communication/ (HAL非依存のCodec・調停)"]
    DEV --> COMM
    DEV --> HAL["STM32 HAL / bxCAN レジスタ"]
    COMM -->|"CanPort のみ"| HAL
    BRIDGE -. "BenchDebug のみ" .-> BENCH["bench/"]
    BENCH --> COMM
</pre>

- `control/` と `ControlCycle` / `RobotSequence` は HAL・CAN・ヒープを使いません。PC 上の単体試験・SIL で実機と同じコードを実行できます。
- bxCAN レジスタに触れるのは `communication/can/CanPort.cpp` だけです。I2C・USB・GPIO・IWDG の HAL 呼び出しは `device/` に閉じています。

---

## 2. 2つのファームウェア

| | 通常FW（`Debug` / `Release`） | 試運転FW（`BenchDebug`） |
|---|---|---|
| ビルドマクロ | なし | `BALANCING_BENCH_BUILD` |
| 成果物 | `balancing_f446.elf` | `balancing_f446_bench.elf` |
| 本体 | `Application`（`app/application.cpp`） | `MotorBench` または `SixAxisBench`（`bench/`） |
| 固定設定 | `F446RuntimeConfig.hpp` の `productionRuntimeConfig` | `f446_motor_bench_runtime.cpp` の `boardConfig`（`BenchProfile::Single` / `SixAxis`） |
| 既定値での動作 | 空設定。CAN受信観測のみでモータ送信なし | `verified=false` のため起動を拒否（`Error_Handler`） |
| 主ループ | 500 Hz の制御周期 ＋ 背景 poll（IMU・CAN・USB・CAN2背景送信） | 500 Hz のベンチ周期のみ（背景 poll なし） |
| IWDG | `productionRuntimeConfig.watchdog`（既定無効） | `boardConfig` 側の独立設定 |

`main.c`・`stm32f4xx_it.c`・`F446Watchdog.cpp`・`f446_motor_bench_runtime.cpp` が `#ifdef BALANCING_BENCH_BUILD` で切り替わり、実行中に両者を行き来する経路はありません。リンクされるシンボルの排他は `tools/verify_f446_build.py --nm` で検査しています。

### 2.1 通常FWの3つの結合状態

通常FWでは、起動時の固定設定によって駆動経路（`DriveRuntime.cpp`）の結合が3段階に分かれます。

| 結合状態 | 条件 | 動作 |
|---|---|---|
| **未結合** | `productionRuntimeConfig` が空（既定） | `ControlCycle` と操作目標更新だけを実行。モータへ何も送信しない |
| **停止専用** | 自作CAN2と停止出力（`stopOutput`）を検証済み設定で有効化 | 常に RS06 停止（Type 4）と C620 全ゼロ電流（`0x200`）だけを送る。`compose` 関数を持たない |
| **実機駆動** | `validPhysicalDriveConfiguration()` が成立し `bindPhysical()` が成功 | `ControlDomain::Physical` の `MotorFramePlan` を結合し、`BALANCING` 中だけ非ゼロ指令を生成。不成立なら停止専用へフォールバック |

PC の SIL（`tests/sil/DriveRuntime.cpp`）は同じ `DriveRuntimeExecution` に人工設定とフレーム生成関数を結合します。SIL 用ヘッダは ARM ビルドで `#error` になり、実機 ELF には入りません。

---

## 3. 通常FWの1周期の責務分担

時系列は [処理順序 §1.2](../diagrams.md) を参照してください。ここでは「どのクラスが何を所有し、何を決めるか」を整理します。

| 段階 | 主体（ファイル） | 決めること | 決めないこと |
|---|---|---|---|
| 周期開始 | `CycleHealthMonitor`（`app/CycleHealthMonitor.cpp`） | TIM7 番号の連続性・重複・欠落、IWDG更新可否の証跡 | 制御・状態 |
| CAN回収 | `CanRuntime`（`device/f446_can1_runtime.cpp`） | RX/TX終端/BusOff の配送、`MotorObservationSnapshot` の世代確定 | 制御・送信内容 |
| 観測固定 | `Application::controlTick`（`app/application.cpp`） | IMU姿勢・F303電源・操作イベントを同一時刻 `nowUs` で固定、DISARM 優先 | 運転状態 |
| 駆動実行 | `DriveExecution`（`app/DriveExecution.cpp`） | 新規周期の確認、送達期限、FAULT解除の停止送達条件、フレーム予約・撤回 | 制御則 |
| 制御演算 | `ControlCycle`（`app/ControlCycle.cpp`） | 推定 → 機構安全 → LQR/VMC → 換算 の実行順、周期ギャップ判定 | CAN・HAL |
| 運転状態 | `RobotSequence`（`app/RobotSequence.cpp`） | `DISARMED`/`ARMING`/`BALANCING`/`FAULT`、FAULT原因、`DesiredMotorState` | 数値計算 |
| モータ状態 | `MotorService` / `MotorCanLink`（`app/`） | RS06 4軸の有効化・停止セッション、フィードバック鮮度 | 運転許可 |
| 送信 | `MotorPeriodicTx` / `CanTxScheduler` | 4 ms/2 ms 世代送信、停止優先、メールボックス終端照合 | 送信可否の判断 |
| 周期後処理 | `Can2ServiceLink` / `DiagnosticsService` / `StatusIndicator` | 応答・FAULT診断・テレメトリ・LED/ブザー | 状態遷移 |

**重要な原則**: `ControlCycle` が計算したトルクだけではモータ送信は許可されません。`RobotSequence` が `DriveAllowed` を返し、かつ `DriveExecution` が結合済みの実機用 `MotorFramePlan` を持つ場合にだけ、非ゼロのフレームが予約されます。

---

## 4. データ所有権（1つの状態に変更者は1つ）

| データ | 所有者（唯一の変更者） | 読み手 |
|---|---|---|
| 運転状態・FAULT記録 | `RobotSequence` | `Application`、`DriveExecution`、`Can2ServiceLink`、`StatusIndicator` |
| RS06 / C620 1軸の状態・鮮度 | `Rs06Motor` / `C620Motor`（`MotorService` が集合所有） | `MotorCanLink`、`CanRuntime`（スナップショット作成） |
| 6軸観測スナップショット | `CanRuntime`（世代番号付きコピー） | `Application` → `ControlCycle` |
| 姿勢 | `ImuAttitudeSource`（`ImuRuntime` 内） | `Application`（50 ms 鮮度で取得） |
| F303 電源状態 | `PowerBoardService` | `Application`（500 ms 鮮度） |
| 操作元・操作目標 | `RemoteControlService` | `DriveRuntimeExecution` |
| 脚長目標・Yaw積分・位置基準 | `BalanceControl` | `ControlCycle` |
| 周期送信の世代・終端 | `MotorPeriodicTx` | `DriveExecution` |
| メールボックスの受付・終端 | `CanTxScheduler`（バスごと） | `CanRouter` |

ISR はイベントを時刻付きで `CanPort` のリングキューへ入れるか、完了フラグを立てるだけです。共有データの読み書きは主ループ側で、極小の `PRIMASK` 区間（例：`CanClock::sample()`）に限っています。

---

## 5. 観測スナップショットと時刻

- 時刻源は DWT `CYCCNT` を拡張した 64 bit µs 単調時計（`CanClock`、`observationClockUs()`）です。CAN・IMU・制御周期で共通です。
- 各フレームは**受信 IRQ の時刻**で記録され、周期内でコピーしても新しい時刻を付けません。
- 鮮度は「取得時刻からの経過」で判定します：RS06 30 ms、C620 20 ms、IMU 50 ms、F303電源 500 ms。
- C620 の累積位置は、受信間隔が `maxCaptureGapUs` 未満かつ半周（4096 count）ちょうどでない場合だけ折返し補正して積算します。条件を外れると連続性喪失をラッチします。
- 車輪原点は自動では変わりません。`resetApplicationWheelReference()` が `DISARMED`・周期外・両CANの空き確認後に `MotorService` と `StateEstimator` の世代を一括で進めます。

---

## 6. CAN の構成

### 6.1 フィルタとバス割り当て

| バス | 受信するもの | フィルタ |
|---|---|---|
| CAN1 | RS06 Type 2 / Type 24（4軸） | Bank 0〜1、マスク方式 |
| CAN2 | C620 `0x201`/`0x202`。自作CAN2を有効にした場合は F303/Pi からの12 ID も | Bank 14〜27、32 bit List（`Can2FilterPlan`） |

### 6.2 送信の優先順位（`CanTxScheduler`）

各バスのメールボックスは3個です。古い指令をソフトウェアに溜めないため、次の順で1件ずつ投入します。

1. **停止枠**：RS06 Type 4 停止（軸ごと）。登録時に未送信の周期指令を破棄する
2. **イベント FIFO**：RS06 Type 3 有効化、Type 24 報告設定など
3. **周期枠**：RS06 Type 1 × 4（4 ms）、C620 `0x200`（2 ms）。新世代は旧世代を置換し、旧世代の終端回収まで重ねない
4. **背景枠**（CAN2、最大1メールボックス）：`Can2ServiceLink` の FAULT診断 → 応答 → テレメトリ

送信完了は TX 終端イベントで照合し、受付から期限内に完了しない周期指令は `requestAbort()` します。駆動中に RS06 各軸または C620 の送達期限が切れると `ExternalFault` で FAULT になります（受信鮮度とは別の監視）。

### 6.3 自作CAN2（F303・Pi との連携）

`Can2ServiceLink` が以下を一括で扱います。ID・ペイロードの正本は [電源CAN2](../specs/protocols/power_can2.md) と [遠隔操作CAN2](../specs/protocols/remote_can2.md) です。

| 受信 | 処理先 |
|---|---|
| `EMERGENCY_STOP`（F303/Pi） | `FaultFlags::EmergencyStop` をラッチ |
| `POWER_STATUS` | `PowerBoardService`（500 ms 鮮度、`On` かつ無故障で `powerReady`） |
| `MOTION_COMMAND` | `RemoteControlService`（`CAN_REMOTE` 選択時のみ有効） |
| `ARM` / `DISARM` / `CLEAR_FAULT` / `SELECT_SOURCE` | 周期入力として `Application` へ。結果は `REMOTE_RESULT` で応答 |
| 診断購読・設定読出し | `DiagnosticsService` / テレメトリスロット |

---

## 7. 操作入力（DualSense と Pi）

<pre class="mermaid">
flowchart LR
    HCD["USB OTG HS (f446_usb_host_port.cpp)"] --> HOST["UsbHostPort (接続世代・URB期限)"]
    HOST --> PROTO["DualSenseProtocol (HID復号)"]
    PROTO --> DS["DualSenseService (長押し判定)"]
    CAN2["Can2ServiceLink"] --> RCS["RemoteControlService"]
    DS --> RCS
    RCS --> TGT["OperatorTarget (前後速度・Yaw角速度)"]
</pre>

- **ARM**：DualSense `OPTIONS` 長押し（`USB_DUALSENSE` 選択時）または CAN `ARM`（`CAN_REMOTE` 選択時）。
- **DISARM**：DualSense `○` 長押し、CAN `DISARM` は**操作元に関係なく有効**。同じ周期の ARM と FAULT 解除を取り消します。
- **操作元切替**：`DISARMED` 中のみ。
- **目標生成**：デッドゾーン、加減速制限、通信断時の減速、復帰時は2サンプル以上かつ一定時間の中立確認が必要です。

---

## 8. 停止と FAULT 解除の実装

1. **停止の送出**：`DISARMED` / `ARMING`（有効化前）/ `FAULT`、あるいは駆動予約の失敗時は、`DriveExecution` が周期指令を `withdraw()`（未送信破棄・送信中 abort）し、C620 ゼロ電流を予約、`MotorService::applySequence(StopAll)` で RS06 4軸に Type 4 を停止枠から送ります。この経路は `MotorFramePlan` を通りません。
2. **ARMING**：全軸停止の確認後、新しいセッション番号で RS06 4軸に Type 3 を送信し、**送信完了後に届いた新規応答**で有効化を確認します。全体の絶対期限内に4軸揃わなければ `ArmTimeout`、1軸でも失敗すれば `EnableFailed` で FAULT です。
3. **FAULT 解除の条件**（`DriveExecution` / `MotorCanLink::stopVerified`）：明示 `CLEAR_FAULT`、観測異常なし、電源 ready、両CAN非BusOff、RS06 4軸すべて `disableConfirmed && feedbackFresh` で停止送信失敗なし、FAULT 発生時刻以降に受付・完了した C620 ゼロ電流があること。同じ周期の ARM は運転開始に使いません。

---

## 9. 試運転FW（`bench/`）

`BenchDebug` では `Application` をリンクせず、`f446_motor_bench_runtime.cpp` が CAN 起動・フィルタ・周期・IRQ を直接扱います。

| | 単軸 `MotorBench` | 6軸 `SixAxisBench` |
|---|---|---|
| 対象 | RS06 1台 または C620 1台 | RS06 × 4 ＋ C620 × 2 |
| 上限（コード定数） | 0.5 Nm / 0.5 A、パルス 200 ms 以下、RS06 有効化期限 150 ms | 全6軸同じ上限 |
| 内部構成 | 単一 `CanPort`（RS06 の場合は任意で受信専用 CAN2 ポート） | 通常FWと同じ `MotorService` / `MotorCanLink` / `MotorPeriodicTx` を使用 |
| CAN2 非常停止 | C620：同一CAN2で受信。RS06：`rs06Can2StopReceiver=true` で受信専用ポートを起動 | CAN2 フィルタで常時受信 |
| 状態 | `Disabled → Stopping → Idle → (Enabling) → Pulsing → Stopping`、異常で `Fault` | 同左 |

毎周期の安全前提（`serviceCanBench` / `serviceCanSixAxisBench`）：

- 外部 `permit` が**その周期に**真であること（保持しない）。駆動中に偽になれば即 `Fault`。
- 実 IWDG が起動済みで、デバッグ停止なし、過去に1回以上更新に成功し、更新失敗がないこと。
- 周期番号が連続し、前周期から 6 ms 未満、周期処理時間も 6 ms 未満であること。新規開始は番号が1つ進んだ周期だけ。

`main.c` は現在 `permit=false`・操作なしを渡しています。実機でパルスを出すには、別途承認された操作元の接続と `boardConfig` の記入が必要です（[実機ベンチ手順](../development/preassembly-bench.md)）。

---

## 10. デバッグの入口

| 症状 | 最初に見る場所 |
|---|---|
| 起動直後に `Error_Handler` で止まる | `validRuntimeConnections()`（`F446RuntimeConfig.hpp`）、`balancing_f446_can_start()`、`startF446Watchdog()` の戻り値 |
| ARM できない | `ApplicationObservation::armReadiness`（`configuration` / `observation` の不足ビット、`application.cpp` の `inspectArm*`） |
| FAULT になる | `RobotSequence` の `triggerFlags`（初回原因）と `subsequentFlags` |
| FAULT が解除できない | `DriveExecution` の解除条件（§8 の3）、`MotorCanLink::stopVerified` |
| モータに指令が出ない | 結合状態（§2.1）、`DesiredMotorState`、`MotorPeriodicTx` の終端・期限 |
| CAN が詰まる | `CanTxScheduler` の受付中トークンと終端、`CanPort` の BusOff・RxLost |
| 周期が抜ける | `CycleHealthMonitor` の診断、`control_tick_overruns`（`main.c`） |

### 関連する詳細記録

[データ所有権の詳細](data-model.md) ／ [観測スナップショット](observation-snapshot.md) ／ [CAN送信調停](can-scheduler.md) ／ [モータ層](motor-layer.md) ／ [操作入力](operator-input.md) ／ [CubeIDE C++設定](cubeide-cpp.md) ／ 要求仕様：[F446基板](../specs/boards/f446_control.md)・[ロボット動作](../specs/behavior/robot_operation.md)
