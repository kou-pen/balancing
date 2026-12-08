# ソフトウェア構成

**基準：2026-12-08、master 1d773f8（#150まで統合）。** 実機非ゼロ指令は未接続です。このページは目標構成ではなく実際のコードを中心に記述します。要求は [仕様](spec-index.md)、実装根拠は [検証記録](verification/index.md)。

## 1. ロボット全体

<pre class="mermaid">
flowchart LR
    PS5["DualSense"] -->|USB| F446["STM32F446"]
    PI["Raspberry Pi"] <-->|CAN2| F446
    PWR["F303 電源基板"] <-->|CAN2| F446
    IMU["BNO055"] -->|I2C| F446
    F446 <-->|CAN1| LEGS["RS06 脚4軸"]
    F446 <-->|CAN2| WHEEL["C620 車輪2軸"]
</pre>

図は機器の接続関係であり、実機全体の動作確認結果ではありません。各機器の実装範囲は次のとおりです。

| 機器・フォルダ | 責務 | 実装状況・入口 |
|---|---|---|
| firmware/f446/ | 500 Hz倒立制御、センサ、6軸モータ、運転状態 | 以下のF446内部構成。実機非ゼロ出力は未接続 |
| firmware/f303/ | 電源状態、プリチャージ、保護、CAN報告 | 電源論理コア・ADC/TIM2入力HAL統合済み。CAN周期統合は#138、TX終端監視は#139統合済み、IWDG接続は#140統合済み、V3 GPIO入力/OFF専用は#141、BUS READYは#142統合済み。GPIO能動出力接続は#143統合済み、起動経路統合は#144統合済み（既定禁止） |
| raspberry_pi/src/ | CAN変換、ROS 2、Web監視・記録、操作 | #135まで操作・速度の隔離結合を統合。Web明示操作のvcan送信試験は#145統合済み |

## F303 — 電源基板の論理構成

<pre class="mermaid">
flowchart LR
    ADC["ADC1 DMA / TIM2"] --> BR["F303InputBridge"]
    RX["CAN FIFO0 / IRQ"] -. CAN開始未有効 .-> PORT["F303CanPort"]
    PORT --> CYCLE["runF303CanCycle"]
    BR --> CYCLE
    CYCLE --> APP["application / 周期管理"]
    APP --> MON["PowerMonitor / 換算・保護"]
    MON --> CAN["PowerCan / 要求集約・報告候補"]
    CAN <-->|"状態評価"| PC["PowerController / 電源状態"]
    CAN --> IO["BoardIO / 論理出力"]
    IO --> GPIO["F303BoardGpio / ON/OFF適用・LED（既定ON禁止）"]
    GPIO -. 実機未検証 .-> OUT["電源回路"]
    OUT -. 入力・EXTI .-> GPIO
    GPIO --> BR
    IO --> GUARD["適用成功・送信直前再確認"]
    GUARD --> PORT
    PORT -. CAN開始未有効 .-> TX["CAN送信"]
    TX --> TERM["TX終端・期限回収"]
    TERM --> PORT
    APP --> WDG["正常周期完了・再確認からIWDG更新（既定無効）"]
</pre>

各モジュールの入口は[フォルダ別コード案内](design/public-api.md)のF303節。電源制御の要求は[F303仕様](specs/boards/f303_power.md)、実装の根拠は[電源基板の検証](verification/index.md)を参照。F303/F446独立周期の電源連携SIL（#109）まで合格。CubeMX生成プロジェクトを取り込み、ADC DMA・TIM2とC++周期入口を接続した入力検証用構成を#136で統合。電源CANのHALポートを#137で統合。CANと1 kHz周期処理の接続を#138で統合。TX終端・期限回収は#139で統合（既定起動ではフィルタ設定のみ）。IWDG起動・周期完了更新を#140で統合（既定無効）。V3回路照合・GPIO入力/EXTI/OFF専用を#141、BUS READYを#142で統合。GPIO能動出力の原子的適用と停止再確認を#143で統合。起動経路とCAN/IWDG更新の最終接続を#144で統合。既定設定では電源ON・CAN開始・IWDG開始を禁止し、実機パラメータは保留。

## Raspberry Pi — ROS 2の構成

<pre class="mermaid">
flowchart LR
    V["既存CAN / 指定時のみ"] --> R["ros2_socketcan receiver"]
    R -->|"from_can_bus"| C["balancing_can / C++"]
    C -->|"状態・観測"| W["balancing_web / Python"]
    W -->|"明示記録"| B["rosbag2 / MCAP"]
    W -->|"LAN HTTP"| U["操作PCブラウザ"]
    W -. 試験用サービス .-> C
    W -. 試験用速度入力 .-> M["twist_mux → ManualCommandGuard"]
    M -. 試験用速度候補 .-> C
    C -. 隔離試験だけ .-> T["SocketCAN sender / 操作・速度"]
    T -. 仮想バスのみ .-> V
</pre>

ノード間はDDSではなくrmw_zenoh_cppのpeer直接通信（router不要、Pi内loopback）。Webは信頼できるLAN内でIP:8080に直接接続する方式。監視・記録Launchは統合済み。#127でSocketCAN受信ノードを追加し、#129のpeer方式vcanでWeb状態表示・MCAP記録まで合格。#130で自動試験を統合。peer方式でホストROS結合7本も合格。#131〜#135で鮮度復帰と速度入力候補・隔離全経路を統合。全7種類のWeb明示操作の実vcan送信を#145で統合。F303 Application・F446模擬HAL実行・Pi論理コアの3機器SILは#146統合済み（[検証記録](verification/three-peer-sil-host.md)）。FAULT解除の現周期観測・停止送達確認は#147統合済み（[検証](verification/f446-fault-clear-host.md)）。Web/ROS/実vcanとF303/F446実コードを同時に結合する試験は#148統合済み（[検証](verification/pi-three-peer-vcan-host.md)）。物理CAN・実機用送信・外部ブラウザは未検証。

[Piのフォルダ別コード案内](design/public-api.md) ／ [Pi仕様](specs/boards/pi.md) ／ [環境構築](development/pi-ros-setup.md) ／ [起動手順](development/pi-monitor-launch.md) ／ [LAN接続](development/pi-remote-monitor.md)。

## 2. F446内部の構成

<pre class="mermaid">
flowchart TB
    CORE["Core/Src/main.c と割り込み"] --> APP["app/ Application"]
    CORE --> IO["device/ HAL・機器接続"]
    IO --> COMM["communication/ CAN・USB"]
    COMM --> APP
    APP --> DRIVE["DriveRuntime 起動・許可境界"]
    DRIVE --> EXEC["DriveExecution 共通周期実行"]
    DRIVE -. 未結合時 .-> CYCLE["app/ControlCycle"]
    EXEC --> CYCLE
    CYCLE --> EST["control/estimator"]
    IO --> FILTER["control/filter 姿勢フィルタ"]
    FILTER --> APP
    CYCLE --> SEQ["RobotSequence 状態判定"]
    CYCLE --> CTRL["control/controller 数学演算"]
    EXEC --> TX["MotorPeriodicTx 共通周期送信管理"]
    TX --> COMM
    CORE -. 別ビルド .-> BENCH["bench/ MotorBench"]
</pre>

| 場所 | 主な責務 | 入口 |
|---|---|---|
| `Core/` | CubeMX生成初期化、TIM7割り込み、主ループ | `Core/Src/main.c` |
| `App/.../app/` | 一周期の管理、運転状態、入力・電源・診断、モータ集合 | `application.cpp` |
| `App/.../control/` | 状態推定、LQR/VMC、機構側→モータ側変換 | `ControlCycle.cpp` から呼ぶ |
| `App/.../communication/` | ワイヤ形式の符号化、CANメールボックス、送信順序 | `CanRouter.cpp`、`CanTxScheduler.cpp` |
| `App/.../device/` | 機器1台の状態・HAL接続・受信時刻 | `f446_can1_runtime.cpp`、`f446_imu_runtime.cpp` |
| `App/.../bench/` | 通常運転と独立した単軸試運転 | `f446_motor_bench_runtime.cpp` |

詳細は [フォルダ別コード案内](design/public-api.md)。実行順は [起動・周期処理図](diagrams.md)。

## 3. 三つの実行経路を混同しない

| 対象 | 何が起動するか | 駆動出力 |
|---|---|---|
| Debug / Release | 通常Application、CAN1/2、IMU起動判断、TIM7、IWDG起動判断 | 既定はモータ送信なし。#88の明示設定時のみRS06停止＋C620全ゼロ |
| BenchDebug | 試運転専用の起動経路 | 既定の未検証設定ではCAN開始前に停止。明示設定で停止確認。模擬操作経路は接続済み、実機パルス入力は未接続 |
| PCのSIL | `tests/sil/DriveRuntime.cpp` と共通 `DriveExecution.cpp` | 人工モデルによるARMING・6軸指令を模擬CANで検証。人工設定とフレーム生成入口はSTM32にリンクしない |

実行中に通常/試運転を切り替える機能はありません。通常ビルドにSILの人工ゲインを投入していません。#149で通常FWとSILが `DriveRuntimeExecution` を共用し、結合・操作目標更新・周期実行・背景処理・終端配送を一元化します。設定選択と生成関数は各アダプタに分離したままです。[検証記録](verification/f446-drive-runtime-common-host.md)。

## 4. 周期と実装状況

| 処理 | 設計周期 | 現在 |
|---|---|---|
| TIM7、状態推定・制御 | 500 Hz / 2 ms | 実装・ホスト検証。実時間未測定 |
| RS06 4軸の通常駆動 | 250 Hz / 4 ms | SILのみ。実機用Type1/Type3は未接続 |
| C620共通電流 | 500 Hz / 2 ms | SIL通常指令、#88通常停止専用ゼロ指令 |
| CAN・IMU受信 | 機器依存 | IRQ／非同期回収と時刻管理を実装 |
| IWDG | 公称500 ms候補 | 更新経路を実装、既定無効、実測未実施 |

状態機械、制御数学、CAN・USB・I2C、表示・診断は実装済みの部分とホスト検証済みの部分があります。どの設定も実機の許可を意味しません。 [最新の検証](verification/index.md) と [残作業](todo/f446.md) を確認してください。

## 5. 安全境界

運転状態は DISARMED / ARMING / BALANCING / FAULT。起動時固定設定の不足と周期観測の不成立は ApplicationObservation::armReadiness に別々に記録する。これは読み取り専用の診断で、許可判定を代替しない。数学fixtureが形式検査を通っても実機駆動未接続・機構安全未検証は解消しない。関節範囲評価レビュー版では、明示設定時に校正後の4関節角を独立評価し、範囲外・確認不能なら既存の機構安全入力を拒否側へ補強する。範囲内は衝突なし・運転許可を意味しない。`RobotSequence` が状態を決定し、`ControlCycle` の数学結果だけではモータ送信を許可しません。通常運転の非ゼロ出力はまだ未接続です。物理非常停止、支持治具、原点・極性・ゲイン・物理上限、実時間・実機動作は未検証。 [動作仕様](specs/behavior/robot_operation.md) と [基板仕様](specs/boards/f446_control.md) が要求の正本です。
