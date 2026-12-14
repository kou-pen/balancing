# 起動・制御周期・通信・停止の処理順序

本書は、実際のソースコードに基づき、**電源投入（起動）からセンサ観測、バランシング制御演算、モータCAN指令送信、停止・FAULT復帰に至るまでの実行順序**を基板別に図解します。

- 各ファイル・クラスの所在と呼び出し元/呼び出し先 → [フォルダ別コード案内](design/public-api.md)
- 制御ブロック内部の数式と関数名の対応 → [制御理論と実装の対応](software-core.md)

---

## 第1部：F446 メイン制御基板（通常運転FW）

### 1.1 起動シーケンス (`Core/Src/main.c`)

電源投入後、`HAL_Init()` より先にリセット原因（`RCC->CSR`）を捕捉し、CubeMX生成の周辺初期化を行ったあと、C ABI ブリッジ関数を順番に呼び出します。いずれか1段階でも失敗すると `Error_Handler()` で割り込みを禁止して停止し、タイマやCANを開始しません。

<pre class="mermaid">
flowchart TB
    RESET["main(): balancing_f446_watchdog_capture_reset_flags()"] --> HAL["HAL_Init / SystemClock 168 MHz / MX_GPIO_CAN_TIM7_I2C_USB_Init"]
    HAL --> BUILD{"ビルド構成マクロ"}
    BUILD -->|"通常FW (Debug / Release)"| APP["balancing_app_init() : F446RuntimeConfig整合検査"]
    APP -->|成功| CAN["balancing_f446_can_start() : DWT時計・CAN1/2フィルタ・IRQ開始"]
    APP -->|失敗| ERR["Error_Handler() : IRQ禁止・停止"]
    CAN -->|成功| IMU["balancing_f446_imu_start() : 明示設定時のみBNO055 I2C開始"]
    CAN -->|失敗| ERR
    IMU -->|未設定または成功| USB["balancing_f446_usb_start() : 明示設定時のみUSB Host開始"]
    IMU -->|開始失敗| ERR
    USB -->|未設定または成功| TIM["HAL_TIM_Base_Start_IT(&htim7) : 500 Hz周期開始"]
    USB -->|開始失敗| ERR
    BUILD -->|"試運転FW (BenchDebug)"| BENCH["balancing_f446_bench_start() : MotorBench / SixAxisBench初期化"]
    BENCH -->|設定成立| TIM
    BENCH -->|未設定または失敗| ERR
    TIM -->|成功| WDG["balancing_f446_watchdog_start() : 明示設定時のみIWDG開始"]
    TIM -->|失敗| ERR
    WDG -->|無効または開始成功| LOOP["while (1) 主ループへ"]
    WDG -->|設定異常・開始失敗| ERR
</pre>

### 1.2 500 Hz 制御周期と背景ポーリングの全体シーケンス

F446はRTOSを使わず、**割り込み（ISR）では時刻付きイベント採取とフラグ更新だけ**を行い、すべての制御演算・状態遷移・CAN送信調停を `main.c` の `while (1)` 主ループ内で順序確定的に実行します。

<pre class="mermaid">
sequenceDiagram
    participant ISR as TIM7 / CAN / I2C / USB ISR
    participant MAIN as main.c while(1)
    participant CANRT as CanRuntime (f446_can1_runtime)
    participant APP as Application (application.cpp)
    participant EXEC as DriveExecution
    participant CYC as ControlCycle
    participant WDG as WatchdogPort (IWDG)

    ISR->>MAIN: TIM7 500 Hz (2 ms) : control_tick_pending=1, ++sequence
    MAIN->>APP: 1. balancing_app_begin_control_tick(sequence)
    APP->>APP: DWT時刻取得 & CycleHealthMonitor::begin()

    MAIN->>CANRT: 2. balancing_f446_can_service()
    CANRT->>CANRT: CAN1/CAN2 RX・TX終端・BusOff回収 → MotorObservationSnapshot固定

    MAIN->>APP: 3. balancing_app_control_tick()
    APP->>APP: 同一時刻nowUsでIMU姿勢・F303電源状態・CAN2/USB操作イベントを固定
    APP->>EXEC: drive_runtime::step() → DriveExecution::step()
    EXEC->>CYC: ControlCycle::step() (状態推定 → LQR/VMC → 状態遷移)
    CYC-->>EXEC: ControlTickResult (RobotSequenceResult + MotorCommandPreview)
    EXEC->>EXEC: 駆動時: MotorFramePlan生成 & 4ms/2ms周期予約 / 非駆動時: withdraw & ゼロ停止予約
    EXEC->>CANRT: MotorService::applySequence & CanTxScheduler::service() → bxCAN送信
    APP->>APP: CAN2コマンド応答・Fault診断・テレメトリ更新・LED/Buzzer出力
    APP->>WDG: CycleHealthMonitor::complete() 成立時のみ HAL_IWDG_Refresh()

    Note over MAIN,CANRT: 4. 次のTIM7割り込みまでの余剰時間（背景ポーリング）
    MAIN->>MAIN: balancing_f446_imu_poll() : BNO055 I2C非同期読出し → 相補フィルタ更新
    MAIN->>CANRT: balancing_f446_can_poll() : メールボックス空き確保のためRX/TX終端を先行回収
    MAIN->>APP: balancing_app_poll() : USB DualSense処理・保留中CAN送信・CAN2背景テレメトリ1件送信
</pre>

### 1.3 `ControlCycle::step()` 内の制御演算と状態判定の順序

1周期（2 ms）の演算コアである `ControlCycle.cpp` は、HALを一切呼ばずに「状態推定 → 機構安全検査 → バランシング制御演算 → モータ換算 → 状態機械更新」を1回ずつ実行します。

<pre class="mermaid">
flowchart TB
    IN["ControlTickInput (同一周期のセンサ観測・操作目標・インターロック)"] --> DT["周期時間差 elapsed 計算 (BALANCING中 6 ms以上で ControlTiming FAULT)"]
    DT --> EST["StateEstimator::update() : 車輪オドメトリ + IMU姿勢 + 脚順運動学 → ControlSnapshot(6状態)"]
    EST --> RANGE["StateEstimator::checkJointRanges() & checkMechanismSafety() : 関節可動範囲・停止余裕包絡"]
    RANGE --> ARM_INIT{"DISARMED中にARM要求?"}
    ARM_INIT -->|はい| CAPTURE["BalanceControl::initialize() : 現在左右脚長を固定目標としてラッチ & Yaw積分クリア"]
    ARM_INIT -->|いいえ| IS_BAL{"現在 BALANCING かつ異常なし?"}
    CAPTURE --> SEQ["RobotSequence::update() : 故障最優先ラッチ & 運転状態・DesiredMotorState決定"]
    IS_BAL -->|はい| REF["BalanceControl::advancePositionReference() : 移動位置基準更新・誤差クランプ"]
    REF --> LQR["BalanceControl::compute() : 6状態LQR → 脚長/Roll PD → 倒立優先車輪配分 → Yaw PI → VMC → ガスばね補償"]
    LQR --> MCMD["MotorCommand::evaluate() : RS06トルク[Nm]・C620電流[A]換算と軸別飽和"]
    MCMD --> SEQ
    IS_BAL -->|いいえ| SEQ
    SEQ --> OUT["ControlTickResult (状態・FAULT記録・DriveAllowed時のみMotorCommandPreview出力)"]
</pre>

### 1.4 CAN受信スナップショットとCAN送信スケジューラ（250 Hz / 500 Hz / 停止優先）

**(A) 受信経路（IRQ採取から観測スナップショットまで）**

<pre class="mermaid">
flowchart LR
    IRQ["CAN1 / CAN2 RX・TX・SCE IRQ"] --> PORT["CanPort::captureInterrupt (DWT時刻付きリングキュー)"]
    PORT --> ROUTER["CanRouter::dispatch (CAN1/CAN2交互回収・外形分類)"]
    ROUTER -->|"RS06 Type2/24 & C620 0x201/0x202"| LINK["MotorCanLink → MotorService (Rs06Motor×4 / C620Motor×2)"]
    LINK --> SNAP["MotorObservationSnapshot (制御周期先頭で世代確定)"]
    ROUTER -->|"CAN2 自作プロトコル 12 ID"| C2["Can2ServiceLink"]
    C2 --> PWR["PowerBoardService (F303電源状態・500 ms鮮度)"]
    C2 --> REM["RemoteControlService (Pi速度指令・操作要求)"]
    C2 --> DIAG["DiagnosticsService (テレメトリ購読・設定読出し)"]
</pre>

**(B) 送信経路（周期レート分離と3メールボックス優先調停）**

STM32 bxCAN の送信メールボックスは各バス3個です。4台ある RS06 の古い指令がソフトウェアキューに滞留しないよう、`CanTxScheduler` は**①停止専用枠 → ②通常イベントFIFO → ③周期指令枠（最新世代上書き） → ④背景テレメトリ（最大1枠）**の厳格な優先順で送信します。

<pre class="mermaid">
flowchart TB
    DEC["DriveExecution::step()"] --> ALLOWED{"DriveAllowed かつ Preview有効?"}
    ALLOWED -->|"はい (BALANCING)"| PLAN["MotorFramePlan::compose() : RS06 Type1×4 + C620 0x200×1"]
    PLAN -->|"4 ms (250 Hz) 境界"| Q1["MotorPeriodicTx::queue(CAN1, RS06×4) : 旧世代未完了なら重ねず待機"]
    PLAN -->|"毎周期 2 ms (500 Hz)"| Q2["MotorPeriodicTx::queue(CAN2, C620 0x200)"]
    ALLOWED -->|"いいえ (DISARMED / ARMING / FAULT / 異常)"| STOP["tx_.withdraw() 旧周期破棄・abort + tx_.queueZero(CAN2 0x200ゼロ電流)"]
    STOP --> SEQ_APPLY["MotorService::applySequence(StopAll / EnableRs06)"]
    Q1 --> S1["CAN1 CanTxScheduler (優先順: 1.RS06 Type4停止 → 2.Type3/24 → 3.Type1周期指令)"]
    SEQ_APPLY --> S1
    Q2 --> S2["CAN2 CanTxScheduler (優先順: 1.停止 → 2.緊急イベント → 3.0x200周期電流 → 4.Can2ServiceLink背景1枠)"]
    STOP --> S2
    S1 --> HW["CanPort::trySend() → bxCAN 3メールボックス → TX終端回収・送達期限監視"]
    S2 --> HW
</pre>

### 1.5 運転状態遷移と停止・復帰 (`RobotSequence.cpp`)

<pre class="mermaid">
stateDiagram-v2
    [*] --> DISARMED
    DISARMED --> ARMING: ARM要求 + 全インターロック成立 (IMU/6軸/電源ON/設定認定/機構Safe/中立)
    ARMING --> BALANCING: 期限内にRS06全4軸のType3送信完了後の新規有効化応答を確認
    ARMING --> DISARMED: 手動DISARM要求
    BALANCING --> DISARMED: 手動DISARM要求
    DISARMED --> FAULT: 非常停止 / 確定故障検出
    ARMING --> FAULT: 非常停止 / 故障 / インターロック喪失 / ARM期限超過 / 有効化失敗
    BALANCING --> FAULT: 非常停止 / 6 ms周期超過 / 通信・送達期限切れ / 関節・停止包絡逸脱 / 電源断
    FAULT --> DISARMED: 明示CLEAR_FAULT + 故障解消 + RS06全4軸無効化確認 + FAULT後のC620ゼロ電流送達完了
</pre>

- **停止時の動作**: `DISARMED` または `FAULT` に入った瞬間、周期駆動フレームを撤回し、RS06 全4軸へ停止フレーム（Type 4）を最優先送出し続け、C620 へ `0x200` 全ゼロ電流を送出します。
- **FAULTラッチと復帰**: 一度 `FAULT` に入ると原因が消えても自動復帰しません。初回原因は `triggerFlags`、後続の二次異常は `subsequentFlags` に分離記録され、明示 `CLEAR_FAULT` と全軸停止送達確認が揃った周期でのみ `DISARMED` に戻ります（同一周期の ARM 同時成立は禁止）。

### 1.6 操作入力・LED表示・車輪原点リセット

<pre class="mermaid">
flowchart LR
    USB["USB Host (DualSense)"] --> DS["DualSenseService (OPTIONS長押しARM / ○長押しDISARM / スティック)"]
    CAN2["Can2ServiceLink (Pi遠隔指令)"] --> REM["RemoteControlService"]
    DS --> REM
    REM -->|"デッドゾーン・通信断減速・復帰時ニュートラル確認・加減速制限"| TARGET["OperatorTarget (目標前後速度・目標Yaw角速度)"]
    TARGET --> EXEC["DriveExecution / ControlCycle"]
</pre>

- **操作元の排他**: 操作元（`USB_DUALSENSE` / `CAN_REMOTE`）の切り替えは `DISARMED` 中のみ受理されます。一方、停止操作（DualSense `○` 長押し DISARM、CAN `DISARM`、CAN `EMERGENCY_STOP`）は選択中の操作元に関係なく常に有効です。
- **車輪原点再設定 (`resetApplicationWheelReference`)**: 電源再投入なしに車輪累積位置をゼロに戻す明示APIです。`DISARMED`・周期外・バス空き確認時に `MotorService`（左右 `C620Motor`）と `StateEstimator` の世代番号を一括更新し、旧世代フレームによる位置ジャンプを防ぎます。

---

## 第2部：F446 試運転ファームウェア (`BenchDebug`)

`BALANCING_BENCH_BUILD` でビルドされる試運転FW（`balancing_f446_bench.elf`）は、通常の姿勢制御を介さずにモータの配線・ID・回転方向・フィードバックを確認するための独立ランタイム（`f446_motor_bench_runtime.cpp`）です。設定プロファイルにより **単軸 (`MotorBench`)** または **6軸 (`SixAxisBench`)** のいずれか一方のみが動作します。

<pre class="mermaid">
flowchart TB
    TICK["TIM7 500 Hz イベント (sequence)"] --> GUARD["serviceCanBench / serviceCanSixAxisBench"]
    GUARD --> CHECK{"毎周期の安全前提: permit==true かつ 周期連続(6 ms未満) かつ 実IWDG起動・更新成功済み?"}
    CHECK -->|"不成立 (駆動中なら即Faultラッチ)"| FAULT_STOP["強制停止 (RS06 Type4停止 + C620 0x200ゼロ電流)"]
    CHECK -->|成立| POLL["CAN受信・TX終端回収 & CAN2 EMERGENCY_STOP監視"]
    POLL --> ESTOP{"CAN2 ESTOP / BusOff / RxLost / モータFault?"}
    ESTOP -->|あり| FAULT_STOP
    ESTOP -->|なし| STATE["Bench状態機械 (Disabled → Stopping → Idle → Enabling → Pulsing → Stopping)"]
    STATE --> TX["上限 0.5 Nm/A・最大 200 ms パルス送信 (非Pulsing時は常時停止/ゼロ電流送信)"]
    TX --> WDG["周期処理時間 6 ms未満確認 → WatchdogPort::refresh() (HAL_IWDG_Refresh)"]
</pre>

- **単軸でもCAN2非常停止を監視**: C620試験時は同一CAN2上で、RS06試験時は `rs06Can2StopReceiver = true` により受信専用CAN2ポートを同時起動して、F303やPiからの `EMERGENCY_STOP` フレームで即座に `Fault` 遮断します。

---

## 第3部：F303 電源基板ファームウェア

### 3.1 起動と 1 kHz 電源監視・CAN周期シーケンス

F303は TIM2 の 1 kHz 更新イベントで ADC1（3チャネル Circular DMA）をトリガし、主ループの `balancing_f303_poll()` で 1 ms ごとに保護判定・GPIO適用・CAN送受信・IWDG更新を実行します。

<pre class="mermaid">
sequenceDiagram
    participant HW as TIM2 (1 kHz) / ADC1 DMA / EXTI / CAN IRQ
    participant BR as F303InputBridge
    participant CYC as F303CanCycle
    participant APP as application::runCycle
    participant CTRL as PowerMonitor / PowerCan / PowerController
    participant GPIO as BoardIO / F303BoardGpio
    participant WDG as F303Watchdog (IWDG)

    HW->>BR: ADC DMA完了時刻記録 & TIM2 pendingTicks++ (滞留>1ならISRで即BRR遮断)
    BR->>BR: BasepriGuard内でGPIO入力・DWT時刻・ADC 3ch生値を一括採取
    BR->>CYC: runF303CanCycle()
    CYC->>CYC: CAN TX終端・期限回収 & RX FIFO0採取 (停止フレームがあれば即BRR遮断)
    CYC->>APP: Application::runCycle(ADC生値, CAN受信バッチ, timingOk)
    APP->>CTRL: 1. PowerMonitor::evaluate (Vbat, Vbus, Imon換算・範囲/過電流判定)
    APP->>CTRL: 2. PowerCan::step (ESTOP > OFF > ON 優先集約) → PowerController::step()
    APP->>GPIO: 3. BoardIO::evaluate → F303BoardGpio::apply (PrimaskGuard前後照合 + BSRR書込み)
    GPIO-->>APP: 適用結果 (失敗時は即forceOff + EmergencyStop再評価でFAULTラッチ)
    CYC->>CYC: 適用後安全再確認 → EmergencyStop / PowerStatus(100ms) / PowerResult の順でCAN送信
    BR->>WDG: GPIO出力レジスタODRと安全条件を再確認し成立時のみ HAL_IWDG_Refresh()
</pre>

### 3.2 プリチャージの内部3段階と電源状態遷移 (`PowerController.cpp`)

大容量コンデンサへの突入電流を防ぐため、電源投入時は内部で **`Charging` → `Overlap` → `BusCheck` → `On`** の4段階を踏みます（外部CANの `POWER_STATUS` には `Charging`〜`BusCheck` の間 `PRECHARGE` と報告し、主経路単独でのバス電圧維持を確認してから `ON` を報告します）。

<pre class="mermaid">
stateDiagram-v2
    [*] --> OFF: 正常な電池接続リセット (POR完全一致)
    [*] --> FAULT: 異常または未判別リセット
    OFF --> Charging: 投入要求 + 新規正常ADC観測 (PB5 Precharge=ON, PB6 Main=OFF)
    Charging --> Overlap: |Vbat - Vbus| <= 許容差 が stableUs 連続成立 (PB5=ON, PB6=ON)
    Overlap --> BusCheck: overlapSettleUs 経過後の新規正常観測 (PB5=OFF, PB6=ON)
    BusCheck --> ON: Vbus正常かつ |Vbat - Vbus| <= 許容差 が stableUs 連続成立 (BUS READY)
    Charging --> FAULT: 保護異常 / 観測欠落 / prechargeTimeoutUs 超過
    Overlap --> FAULT: 保護異常 / 電圧差逸脱 / overlapTimeoutUs 超過
    BusCheck --> FAULT: 保護異常 / バス電圧低下 / busCheckTimeoutUs 超過
    ON --> FAULT: 過電圧・低電圧・持続過電流・ON時電圧差超過・ハード異常・CAN ESTOP
    Charging --> OFF: CAN POWER_OFF または 物理ESTOP
    Overlap --> OFF: CAN POWER_OFF または 物理ESTOP
    BusCheck --> OFF: CAN POWER_OFF または 物理ESTOP
    ON --> OFF: CAN POWER_OFF または 物理ESTOP
    OFF --> FAULT: CAN ESTOP または ハード異常
    FAULT --> Charging: 明示CAN POWER_ON + 新規正常ADC観測 (CAN POWER_OFFでは解除しない)
</pre>

### 3.3 ハードウェア即時遮断の多層経路

1 kHz 主ループを待たず、以下のいずれが発生しても即座に `GPIOB->BRR = PB5 | PB6` で両MOSFETを同時遮断します。
1. **Priority 0 EXTI 割り込み**: 過熱 (`TPS_FLT_T_N`)・過電流 (`TPS_FLT_I_N`)・物理非常停止 (`ESTOP_OK`) の立下りエッジ（`BasepriGuard` 排他区間中も最優先で割り込む）。
2. **CAN RX / エラー割り込み**: `EMERGENCY_STOP`・`POWER_OFF` 受信または `Bus-Off` 検出時点。
3. **ADC Overrun / DMAエラー割り込み**: 異常検出時点で即時遮断（OFF確認後に主ループが 100 ms 間隔でADC再開を試行するが、`FAULT` ラッチは維持）。
4. **TIM2 周期滞留割り込み**: `pendingTicks > 1`（1 ms 以内に前周期が完了しなかった瞬間）。
5. **GPIO ON 書込み前後の二重照合**: `BSRR` 書込み直前・直後の `IDR`/`ODR`/CAN停止フラグ不一致時。
6. **CPU例外ハンドラ (`stm32f3xx_it.c`)**: `NMI` / `HardFault` / `MemManage` / `BusFault` / `UsageFault` 発生時に HAL 非経由で直接 `GPIOB->BRR` を叩いて停止。
7. **IWDG ハードウェアリセット & 外部プルダウン**: リセットによるピン High-Z 期間も回路側の外部 10 kΩ プルダウン抵抗で Low を維持。

---

## 第4部：Raspberry Pi（ROS 2 & Web UI）

### 4.1 CAN受信からブラウザ監視・rosbag2記録までの流れ

<pre class="mermaid">
flowchart LR
    CAN["SocketCAN (カーネル受信時刻)"] --> SC["ros2_socketcan receiver"]
    SC -->|"from_can_bus"| NODE["CanReceiveNode (CanPeer復号 + PeerState鮮度管理)"]
    NODE -->|"power/status, robot/status (500 ms鮮度)"| STATE["balancing_web : MonitorState"]
    NODE -->|"robot/attitude 他 観測8トピック (250 ms鮮度)"| STATE
    STATE -->|"GET /api/state (100 ms poll)"| UI["ブラウザ監視画面 (/)"]
    NODE -->|"公開トピック群"| REC["Recorder : ros2 bag record (MCAP子プロセス)"]
    UI -->|"POST /api/recording/start, stop"| REC
</pre>

- 単軸ベンチ監視（`/motor-bench`）および 6軸2バス監視（`six_axis_monitor.launch.py` → `/six-axis-monitor`）では、モータ生フィードバック（RS06 Type 2/24、C620 `0x201/0x202`）を `motor_feedback.py` で直接復号して波形・鮮度を表示します。

### 4.2 スコープ付き明示操作と手動速度指令のシーケンス

物理CANへの送信は明示的な起動引数を指定し、かつブラウザ接続をローカル（`127.0.0.1`）に限定したときのみ有効になります。

<pre class="mermaid">
sequenceDiagram
    participant UI as ローカルブラウザ (127.0.0.1)
    participant WEB as balancing_web (OperationTest / ManualInputTest)
    participant MUX as twist_mux
    participant NODE as CanReceiveNode (OperationGate / MotionCandidate)
    participant BUS as SocketCAN (CAN2)

    Note over UI,BUS: 明示操作 (POWER_ON / OFF / ARM / DISARM / CLEAR_FAULT / SELECT_SOURCE / ESTOP)
    UI->>WEB: POST /api/operation/submit (CSRFトークン照合・停止はキュー先頭割込み)
    WEB->>NODE: Operate.srv (operation, source, correlation_id)
    NODE->>NODE: OperationGate事前検査 (scope: robot / power / stop / bench_estop)
    NODE->>BUS: OperationCanSocket 非ブロッキング単発送信 (再送なし) & PeerState追跡登録
    BUS-->>NODE: F303 PowerResult または F446 RemoteResult 応答フレーム
    NODE-->>WEB: robot/operation_result (MATCHED / TIMEOUT / CANCELLED) & 旧状態キャッシュ失効

    Note over UI,BUS: 認定手動速度入力 (physical_web_motion:=true 時のみ)
    UI->>WEB: POST /api/input-test/open → update (初回は中立0,0強制・押下中60 ms更新)
    WEB->>MUX: cmd_vel_manual (TwistStamped, 10 ms周期 / 解放時はゼロ1回送出)
    MUX->>NODE: cmd_vel
    NODE->>NODE: MotionCandidate検査 (単調時刻・認定期限・上限・Power=ON・BALANCING/中立)
    NODE->>BUS: MOTION_COMMAND (0x0880c401) 単発送信
</pre>
