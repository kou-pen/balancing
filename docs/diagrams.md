# 起動・周期・通信の処理順序

対象は停止専用送信・ARM準備診断・車輪原点再設定・駆動実行共通化の実装。実際の呼び出し順と将来仕様を分けます。クラスの所在は [フォルダ別コード案内](design/public-api.md)。

## 1. 通常起動と試運転起動

<pre class="mermaid">
flowchart TB
    RESET["main: RCCリセット原因取得"] --> HAL["HAL_Init / クロック / 周辺初期化"]
    HAL --> MODE{"ビルド構成"}
    MODE -->|Debug / Release| APP["balancing_app_init"]
    APP -->|成功| CAN["balancing_f446_can_start"]
    APP -->|失敗| ERROR["Error_Handler"]
    CAN -->|成功| IMU["balancing_f446_imu_start"]
    CAN -->|失敗| ERROR
    MODE -->|BenchDebug| BENCH["balancing_f446_bench_start"]
    BENCH -->|既定無効または失敗| ERROR
    BENCH -->|設定成立時| TIMER["HAL_TIM_Base_Start_IT"]
    IMU -->|未有効化または開始成功| USB["balancing_f446_usb_start"]
    IMU -->|明示設定の開始失敗| ERROR
    USB -->|未有効化または開始成功| TIMER
    USB -->|明示設定の開始失敗| ERROR
    TIMER -->|成功| WDG["balancing_f446_watchdog_start"]
    TIMER -->|失敗| ERROR
    WDG -->|無効または開始成功| LOOP["while 1 主ループ"]
    WDG -->|失敗| ERROR
</pre>

`Core/Src/main.c` のUSER CODEが入口です。Application初期化は成否を返し、失敗時にはCAN・TIM7・IWDGに進みません。通常FWの設定は F446RuntimeConfig.hpp の productionRuntimeConfig に集約します。IMU・USB Hostの未有効化は正常な未起動として扱い、明示設定の開始失敗時には周期へ進みません。IWDGは既定無効。周辺初期化と実際の通信開始は別です。

## 2. 割り込みと通常制御周期

<pre class="mermaid">
sequenceDiagram
    participant T as TIM7 ISR
    participant M as main
    participant A as Application
    participant C as CanRuntime
    participant P as ControlCycle
    participant W as WatchdogPort
    T->>M: pending と sequence を更新
    M->>A: begin_control_tick(sequence)
    A->>A: CycleHealthMonitor.begin
    M->>C: balancing_f446_can_service
    C->>C: CAN1/2イベント回収と観測コピー
    M->>A: balancing_app_control_tick
    A->>A: 観測と操作・電源を固定
    A->>P: drive_runtime::step → DriveExecution（明示設定時）→ ControlCycle.step
    P-->>A: ControlTickResult
    Note over A: #88の明示設定時は停止予約・送信処理も行う
    A->>A: 診断・表示・観測ack
    A->>W: 健全な完了証跡がある場合のみrefresh
    A->>A: ARM準備の観測診断を更新
    M->>M: imu_poll と app_poll
</pre>

タイマISRは演算しません。主ループが未処理番号を回収します。実測時刻を使用し、同じデータに新しい測定時刻を付けません。欠落・重複・未完了は周期監視で区別されます。

## 3. CAN受信から観測まで

<pre class="mermaid">
flowchart LR
    IRQ["CAN1/2 IRQ"] --> PORT["CanPort.captureInterrupt"]
    PORT --> QUEUE["時刻付きRX/TX/異常イベント"]
    QUEUE --> ROUTER["CanRouter: 主ループ配送"]
    ROUTER --> ML["MotorCanLink"]
    ML --> MS["MotorService"]
    MS --> M["RS06×4 / C620×2"]
    MS --> SNAP["MotorObservationSnapshot"]
    ROUTER --> C2["Can2ServiceLink"]
    C2 --> P["PowerBoardService"]
    C2 --> R["RemoteControlService"]
    C2 --> D["DiagnosticsService"]
</pre>

CAN2自作通信は設定が有効な場合だけ配送します。受信の分類と数値の復号、機器状態の保持は別の責務です。TX終端はSchedulerで照合した後で要求元へ配送します。

## 4. ControlCycleの数値処理

<pre class="mermaid">
flowchart TB
    IN["ControlTickInput"] --> EST["StateEstimator.update"]
    EST --> SNAP{"ControlSnapshotが成立?"}
    SNAP -->|成功| MATH["必要時 BalanceControl.initialize / compute"]
    SNAP -->|失敗| SEQ["RobotSequence.update"]
    MATH --> CMD["MotorCommand.evaluate"]
    CMD --> SEQ
    IN --> LIMIT["関節範囲・実機用途の独立停止包絡判定"]
    LIMIT --> SEQ
    IN --> SEQ
    SEQ --> RES["ControlTickResult"]
    RES --> PREVIEW["条件成立時のみ用途付き指令候補"]
    PREVIEW --> FRAME["DriveExecution → MotorFramePlan → CAN送信所有者"]
</pre>

演算はARM前の脚長初期化や、既にBALANCINGの場合など必要なときだけ行います。状態機械は一周期に一度更新します。関節範囲に加え、実機用途では独立した認定済み停止包絡から当該周期の機構安全を評価します。通常FWは認定済み固定設定から実機用結合を選択できますが、現在の製品設定は空で駆動は許可されません。

## 5. 共通駆動実行と停止専用出力

<pre class="mermaid">
flowchart TB
    NORMAL["通常 DriveRuntime"] --> CHECK{"明示停止設定"}
    CHECK -->|未設定| OFF["ControlCycleのみ・送信なし"]
    CHECK -->|成立| ELIGIBLE{"実機用固定設定が成立?"}
    ELIGIBLE -->|いいえ| EXEC["DriveExecution"]
    ELIGIBLE -->|はい・実機用途| PHYSICAL["実機用MotorFramePlan"]
    PHYSICAL --> EXEC
    SIL["PCのみ: 人工設定とフレーム生成"] --> EXEC
    EXEC --> CYCLE["ControlCycle: 1回の状態判定"]
    EXEC --> STOP["MotorService: 状態要求"]
    STOP --> LINK["MotorCanLink"]
    EXEC --> TX["MotorPeriodicTx: ゼロ、駆動許可時4/2ms指令"]
    LINK --> S1["CAN1 Scheduler"]
    TX --> S1
    TX --> S2["CAN2 Scheduler"]
    S1 --> ACK["IRQ → Router → 終端照合"]
    S2 --> ACK
    ACK --> EXEC
</pre>

停止専用設定ではStopAllとC620全ゼロに限定します。実機用固定構成の成立時だけ共通実行所有者に実機用途のMotorFramePlanを結合します。人工設定・人工生成コールバックはSIL専用です。現在の空の製品設定では結合しません。共通DriveExecutionは状態判定を一周期に一度だけ実行し、MotorPeriodicTxの世代・終端管理を再利用します。RS06は3メールボックスで4軸を停止します。

## 6. 操作・電源・表示

<pre class="mermaid">
flowchart LR
    USB["USB HCD / Host"] --> PROTO["DualSenseProtocol"]
    PROTO --> HID["DualSenseService"]
    HID --> R["RemoteControlService"]
    CAN["Can2ServiceLink"] --> R
    CAN --> PWR["PowerBoardService"]
    R --> A["Application"]
    PWR --> A
    A --> S["RobotSequence"]
    S --> D["DiagnosticsService"]
    S --> LED["StatusIndicator"]
    LED --> GPIO["StatusIndicatorPort / GPIO"]
</pre>

操作量とARM/DISARMイベントは別です。電源報告はON操作の代わりではありません。USB・CAN2自作通信・GPIO出力には明示設定が必要です。

## 7. 運転状態の仕様と実装境界

<pre class="mermaid">
stateDiagram-v2
    [*] --> DISARMED
    DISARMED --> ARMING: ARMと全前提成立
    ARMING --> BALANCING: 4軸の当該セッション確認
    ARMING --> DISARMED: DISARM
    BALANCING --> DISARMED: DISARM
    DISARMED --> FAULT: 故障
    ARMING --> FAULT: 故障/期限/有効化失敗
    BALANCING --> FAULT: 故障
    FAULT --> DISARMED: 明示CLEAR_FAULTと現周期観測・停止送達・保護条件成立
</pre>

これは [動作仕様](specs/behavior/robot_operation.md) の簡略図で、詳細な例外や条件は仕様と `RobotSequence.cpp` に従います。SILでは一連の遷移を検証済み。FAULT解除（#147）ではApplicationの観測確認→DriveExecutionの停止確認→ControlCycleの現周期推定・保護確認→RobotSequenceの一度の判定となる。解除と同周期のARMは運転開始に流用しない。通常FWとSILの周期実行所有者を共用するレビュー版を追加しました。実機用生成境界と独立機構判定のコードは結合済み。実機ARMING・非ゼロ駆動には検証済みパラメータ・停止包絡・送達期限・IWDG・新規観測の確認が必要で、製品設定の採用は未実施です。物理非常停止は別系統です。

## 8. IWDG

<pre class="mermaid">
flowchart LR
    START["番号付き周期開始"] --> PROCESS["CAN回収・制御/停止・診断"]
    PROCESS --> DONE{"CycleHealthMonitor.complete"}
    DONE -->|有効な新規完了| PORT["WatchdogPort"]
    PORT --> WDG["F446Watchdog / HAL_IWDG_Refresh"]
    DONE -->|未完了・重複・欠落等| NO["更新しない"]
</pre>

IWDGを有効にした場合のみ更新されます。FAULT中でも停止処理を完了した健全周期は更新可。ISR・背景pollだけでは更新しません。物理リセット期限は未測定。

## 9. ARM準備診断

<pre class="mermaid">
flowchart LR
    CFG["起動固定の数学設定"] --> FORM["inspectArmConfiguration"]
    BUS["CAN起動成功時の軸割当"] --> FORM2["inspectArmMotorConfiguration"]
    FORM --> STATIC["configuration 不足ビット"]
    FORM2 --> STATIC
    OBS["最新周期の観測・推定・電源"] --> DYNAMIC["inspectArmObservations"]
    DYNAMIC --> LIVE["observation 不足ビット"]
    STATIC --> REPORT["ApplicationObservation.armReadiness"]
    LIVE --> REPORT
</pre>

ARM準備診断は状態機械へ許可を与えない。実機駆動経路が未接続であることと、実機機構安全の未検証を常に報告する。起動時の数値形式検査と毎周期の観測不成立を区別する。

## 10. 車輪原点の明示再設定

<pre class="mermaid">
flowchart TB
    A["resetApplicationWheelReference"] --> B{"明示許可・DISARMED・周期外・操作/故障なし"}
    B -->|不成立| N["拒否・通常配送を維持"]
    B -->|成立| C{"推定器世代・両CANの空きと異常確認"}
    C -->|不成立| N
    C -->|成立| D["MotorService: 左右世代を一括更新"]
    D --> E["StateEstimator.reset: 同じ次世代へ"]
    E --> F["旧観測・推定・待機テレメトリを無効化"]
    F --> G["左右の新規報告を待つ"]
</pre>

原点更新は受信復旧やARM/DISARMでは自動実行しません。旧イベントを廃棄して強制的に空にしない設計です。現在はSILで明示APIを検証し、実機の操作経路には接続していません。

## 11. 単軸試運転の明示操作

<pre class="mermaid">
flowchart TB
    T["TIM7 番号付き周期"] --> S["serviceCanBench"]
    S --> B["MotorBench.poll: CAN回収・保護・停止確認"]
    B --> O{"正常周期・FAULTなし・明示操作あり"}
    O -->|あり、ホストのみ| A["STARTまたはSTOP: 同時ならSTOP"]
    O -->|なし| TX["既存状態に従い送信"]
    A --> TX
    TX --> C["選択した1バスのCAN送信"]
</pre>

実機C入口は操作なし固定。既定の起動設定は無効。操作は再試行しない。既存の停止・期限・IWDG監視を維持する。

## 12. 詳細資料

- [CAN送信調停](design/can-scheduler.md)
- [観測データの流れ](design/observation-snapshot.md)
- [制御数学](software-core.md)
- [単軸試運転](design/motor-layer.md)
- [検証記録](verification/index.md)

整理前の詳細図（旧C11、SILの各段階、ジャンプ等）は [整理前の全文（Git履歴）](https://github.com/kou-pen/balancing/blob/cb3abeda89acdbcb08fd9890735f2b8c95ed9d83/docs/diagrams.md) に保存されています。ジャンプは [後続仕様](specs/behavior/jump.md) です。

## F303 PowerController（論理実装・レビュー版）

<pre class="mermaid">
stateDiagram-v2
    [*] --> OFF: バッテリー接続
    [*] --> FAULT: 異常または未判別リセット
    OFF --> Charging: 投入意図と新規正常観測
    Charging --> Overlap: 電圧差の連続成立
    Overlap --> BusCheck: 新規観測と切替待機成立 / プリチャージ解除
    BusCheck --> ON: 解除後の新規正常観測が連続成立
    Charging --> FAULT: 保護異常または期限
    Overlap --> FAULT: 保護異常または期限
    BusCheck --> FAULT: 電圧異常・欠測・期限
    ON --> FAULT: 保護異常
    Charging --> OFF: 通常OFFまたは物理ESTOP
    Overlap --> OFF: 通常OFFまたは物理ESTOP
    BusCheck --> OFF: 通常OFFまたは物理ESTOP
    ON --> OFF: 通常OFFまたは物理ESTOP
    OFF --> FAULT: CAN ESTOPまたは保護異常
    FAULT --> Charging: 明示POWER_ONと新規正常観測
</pre>

Charging・Overlap・BusCheckは外部へPRECHARGEと報告する。ONはBUS READYであり独立導通証明ではない。CAN ESTOP/保護異常は全段階でFAULT。物理ESTOPによるOFFでは投入意図を維持し、CAN OFFでは消去する。GPIOは#141でOFF専用経路を統合。能動出力適用は#143で統合、ONは既定禁止。

## F303 ADC観測から電源状態判定まで（論理コア）

<pre class="mermaid">
flowchart LR
    ADC["ADC/DMA（未接続）"] -.-> S["PowerAdcSample 生値と取得時刻"]
    S --> M["PowerMonitor.evaluate"]
    C["PowerController"] -->|現在状態| M
    M --> O["PowerObservation 物理量・valid・protectionOk・busVoltageReady"]
    O --> I["PowerInputs（結合試験で接続）"]
    I --> C
    C --> R["論理出力要求"]
    R -.-> GPIO["BoardIO（未実装）"]
</pre>

Monitorは電源状態を変更せず、Controllerが唯一の状態所有者。観測と保護判定の境界を実際のControllerへ渡すホスト結合試験を追加した。GPIO/ADC/周期処理への接続は未実装。

## F303電源CANの論理対向（ホスト）

<pre class="mermaid">
flowchart LR
    RX["F446/Pi要求フレーム"] --> PC["PowerCan"]
    CODEC["既存PowerBoardCodec"] <--> PC
    OBS["PowerInputs"] --> PC
    PC -->|1周期1回| CTRL["PowerController"]
    CTRL --> PC
    PC --> TX["論理出力・送信候補"]
    TX -->|POWER_STATUS| F446["F446 PowerBoardService"]
    TX -.-> IO["GPIO適用・実CAN送信（未接続）"]
</pre>

同周期の要求はESTOP、OFF、ONの優先順。状態報告と応答の符号化は既存Codecを使用する。F446の受信サービスには実フレーム形式の候補を直接渡して検証した。実バスでの送信完了を確認したものではない。

## F303基板論理出力とLED（レビュー版）

<pre class="mermaid">
flowchart LR
    CTRL["PowerController / PowerCan"] --> IO["BoardIO.evaluate"]
    GATE["出力直前の安全条件"] --> IO
    IO --> OUT["両電源の論理出力要求"]
    IO --> LED["LEDの論理点灯"]
    OUT -.-> GPIO["実GPIO（未接続）"]
    LED -.-> GPIO
</pre>

BoardIOは状態の所有者ではなく、出力要求の整合と安全条件を確認する。実GPIOへの適用と遮断ラッチ確認の不可分性、拒否時のController通知とCAN候補破棄は今後の接続作業。

## F303 applicationの周期処理（論理統合）

<pre class="mermaid">
flowchart TD
    T["1 kHzタイマ通知・ADC・CANスナップショット"] --> A["application.runCycle"]
    A --> M["PowerMonitor"]
    M --> C["PowerCan / PowerController"]
    C --> B["BoardIO"]
    B --> G{"出力適用コールバック成功?"}
    G -->|成功・周期正常| X["CAN候補とIWDG更新許可"]
    G -->|失敗| F["FAULT・候補破棄・IWDG更新なし"]
    G -->|周期異常| F
</pre>

ADC/TIM2とCAN IRQのソフトウェア入口を実装済み。出力適用コールバックはホスト上の模擬基板に置き換える。既定起動ではCANを開始せず、実GPIOへの適用は行わない。

## F303 CANと1 kHz周期の接続

<pre class="mermaid">
sequenceDiagram
    participant I as CAN IRQ / F303CanPort
    participant M as F303InputBridge / F303CanCycle
    participant A as Application
    participant B as 出力適用（模擬基板）
    I->>I: FIFO0取得・停止イベント記録
    M->>I: serviceTx（周期通知なしでも実施）
    M->>I: IRQ排他でcapture / take
    M->>A: ADC・周期・CANバッチ
    A->>B: BoardIO論理要求
    B-->>A: 適用結果
    A-->>M: 周期結果・送信候補
    M->>I: 新規受信・停止再確認
    alt 周期完了・外部送信許可・停止なし
        M->>I: ESTOP、STATUS、応答の順で受付
    else 適用失敗・停止・送信許可なし
        M->>I: 既存メールボックス取消要求、候補破棄
    end
</pre>

起動経路レビュー版ではCAN開始/送信・IWDG開始/更新を固定設定と適用証跡の最終確認に接続する。既定設定はCAN未開始・IWDG無効・電源ON禁止。V3 GPIO入力とfalling EXTIによる両EN Lowを#141、BSRRによる出力適用と前後再確認を#143で統合。実機の物理遮断は未検証。TX監視はTME割込を無効にしてRQCP/TXOK/ALST/TERRをメインループで回収する。期限値は明示設定が必要で実機値未確定。取消要求は取消完了とは別。

## F303 IWDG起動・更新（レビュー版）

<pre class="mermaid">
flowchart TD
    R["main: RCC CSR保存"] --> I["HAL・ADC DMA・TIM2初期化"]
    I --> S{"F303Watchdog.start"}
    S -->|既定無効| C["1 kHz Application"]
    S -->|明示設定で開始成功| C
    S -->|起動失敗| E["Error_Handler"]
    C --> G{"正常完了・新規周期・最終確認成立?"}
    G -->|IWDG開始済み・成立| W["HAL_IWDG_Refresh"]
    G -->|未成立/無効| N["更新なし"]
    W -->|失敗| N
</pre>

正常完了したFAULT保持周期も更新対象。IRQや周期通知なしのpollからは更新しない。既定設定は無効かつ再確認コールバック未接続。リセット原因は生値保存のみで、PORフラグから自動投入を推論しない。期限・LSI・物理遮断は実機確認後。

## Raspberry PiのROS 2操作インターフェース（試験モード接続）

[ROS 2インターフェース設計](design/pi-ros-interfaces.md) に、サービス受付、CAN応答と状態報告の分離を示すシーケンス図を掲載する。

[操作受付・試験用送信候補](design/pi-ros-operation.md)に、通常起動と試験モードの区別、実CANに接続しない候補受付・照合のシーケンスを掲載する。

## Raspberry Piの手動速度指令（CAN未接続）

<pre class="mermaid">
flowchart LR
    MAN["cmd_vel_manual / TwistStamped"] --> MUX["twist_mux / 手動のみ"]
    MUX --> RAW["cmd_vel_mux"]
    RAW --> GUARD["manual_command_guard"]
    GUARD --> OUT["cmd_vel / stamp保持"]
    OUT -.-> CAN["CAN送信境界（未接続）"]
</pre>

[手動mux設計](design/pi-manual-mux.md)を参照。自律入力は登録しない。

## Raspberry PiのWeb状態監視

[Web状態モニター設計](design/pi-web-monitor.md)にROS購読からHTTP表示までの処理図を掲載する。[試験用Web操作](design/pi-web-operation.md)にHTTP受付から人工CAN候補・応答照合までの図を掲載する。実機操作は未接続。[rosbag2記録管理](design/pi-web-recording.md)に独立記録プロセスの処理図を掲載する。

[隔離vcan結合試験](development/pi-vcan-test.md)に実SocketCANノードと仮想バスの試験構成を掲載する（4試験群PASS）。

[監視・記録用Launch](development/pi-monitor-launch.md)に起動対象とrouterなしpeer通信の境界を掲載する。SocketCANは受信インターフェースを指定した場合のみ起動する。送信・実機操作は起動しない。

[Web非駆動入力試験](design/pi-web-input-test.md)にHTTP入力と試験キャッシュの境界を掲載する。

[LAN直接監視](development/pi-remote-monitor.md)に外部PCからの接続手順を掲載する。
