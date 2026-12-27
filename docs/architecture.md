# システム全体アーキテクチャ

本書は、バランシングロボットのソフトウェア群が**現在どのように構成され、3つの基板（F446・F303・Raspberry Pi）とオフラインツールがどう役割分担しているか**を説明します。

- 起動から制御・送信・停止までの時系列の呼び出し順 → [処理順序・シーケンス図](diagrams.md)
- 制御アルゴリズムと数式・実装関数の対応 → [制御理論と実装の対応](software-core.md)
- 全ソースファイルの所在と呼び出し関係 → [フォルダ別コード案内](design/public-api.md)

---

## 1. ハードウェア接続と3基板の責務分離

ロボットは2系統の独立した 1 Mbps Classic CAN バス（**CAN1**・**CAN2**）を中心に、3台の計算機で責務を明確に分離しています。

<pre class="mermaid">
flowchart LR
    subgraph SENSORS["直接センサ・操作器"]
        PS5["DualSense コントローラ"]
        IMU["BNO055 6軸IMU"]
    end

    subgraph COMPUTE["3基板構成"]
        F446["STM32F446 メイン制御基板 / 500 Hz"]
        F303["STM32F303 電源基板 / 1 kHz"]
        PI["Raspberry Pi / ROS 2 Jazzy + Web"]
    end

    subgraph ACTUATORS["6軸アクチュエータ"]
        RS06["CAN1: RS06 脚モータ × 4 (左A/B, 右A/B)"]
        C620["CAN2: C620 + M3508 車輪 × 2 (左ID1, 右ID2)"]
    end

    PS5 -->|"USB OTG HS (FS PHY)"| F446
    IMU -->|"I2C1 (100 kHz)"| F446
    F446 <-->|"CAN1 (29bit拡張 / 指令250 Hz)"| RS06
    F446 <-->|"CAN2 (11bit標準 0x200 / 指令500 Hz)"| C620
    F303 <-->|"CAN2 (29bit自作v1 / 電源状態100 ms・ESTOP)"| F446
    PI <-->|"CAN2 (29bit自作v1 / 監視・操作・速度)"| F446
    PI <-->|"CAN2 (29bit自作v1 / 電源ON/OFF・状態・ESTOP)"| F303
</pre>

| 基板・領域 | フォルダ | 周期 | 担当する責務 | 担当しないこと（分離境界） |
|---|---|---|---|---|
| **STM32F446 メイン制御** | `firmware/f446/balancing_f446/` | **500 Hz** (2 ms) | 姿勢・脚・車輪の状態推定、LQR/VMC制御演算、RS06/C620へのトルク・電流指令送信、運転状態（`DISARMED` / `ARMING` / `BALANCING` / `FAULT`）の決定 | 主電源MOSFETの直接駆動、高電圧ADC監視、大容量ログ保存 |
| **STM32F303 電源基板** | `firmware/f303/balancing_f303/` | **1 kHz** (1 ms) | 12Sバッテリ・駆動バス電圧・電流のADC監視、プリチャージと出力状態の管理、駆動バス保護、物理非常停止の独立遮断とCAN停止処理 | モータ制御、姿勢演算、複雑な上位通信 |
| **Raspberry Pi** | `raspberry_pi/src/` | イベント駆動 + Web 10〜20 Hz | CAN2フレームのROS 2トピック変換、ブラウザでの状態監視、rosbag2（MCAP）記録、スコープ制限付きの明示操作・手動速度送信 | **500 Hz実時間フィードバック制御**（Piが停止・切断してもF446とF303だけで安全停止できる設計） |
| **オフラインPCツール** | `tools/` | オフライン実行 | 実機CANログからの校正候補JSON生成、CAD質量モデルからの離散LQRゲイン設計・Webシミュレーション、ビルド・テスト一括実行 | 実機への直接CAN送信やファームウェア設定の自動書き換え |

### 2つのCANバスの使い分け

- **CAN1（脚モータ専用バス）**: RobStride RS06 4台（左A・左B・右A・右B）のみを接続します。29bit拡張IDを使用し、通常駆動時は 4 ms（250 Hz）ごとに4台分の純トルク指令（Type 1）を送信します。
- **CAN2（車輪＋基板間連携バス）**:
  - **標準11bit ID (`0x200`, `0x201`, `0x202`)**: DJI C620 車輪ドライバ2台への 500 Hz 電流指令とフィードバック。
  - **拡張29bit ID（自作プロトコル v1 全35種）**: F446・F303・Pi 間の非常停止（最優先 Priority 0）、電源ON/OFF・状態報告、ARM/DISARM/FAULT解除・速度指令、テレメトリ配信。C620予約領域（`0x1FF–0x208`, `0x700`）と衝突しないビット配置になっています（詳細: [CAN ID総覧](can-id-table.md)）。

---

## 2. 通常運転用ファームウェアと試運転用ファームウェアの分離

実機テストを段階的に安全に進めるため、**通常運転用FW**と**試運転（ベンチ）用FW**は同一バイナリ内のモード切替ではなく、**コンパイル時に排他リンクされる別バイナリ**として構成されています。さらにPC上での閉ループ検証用に **SIL（Software-in-the-Loop）** があります。

### 2.1 F446 のビルド構成と実行経路

| 構成名 | ビルドマクロ / 成果物 | 起動する本体 | 用途とモータ出力範囲 |
|---|---|---|---|
| **通常FW** (`Debug` / `Release`) | マクロなし / `balancing_f446.elf` | `Application` (`app/application.cpp`) | 500 Hz 状態推定・LQR/VMC制御・運転状態機械をすべて実行。<br>・既定の空設定 (`productionRuntimeConfig{}`) では受信観測のみでモータ送信なし。<br>・停止専用設定時は RS06 停止 (Type 4) ＋ C620 ゼロ電流のみ送信。<br>・実機用の全校正・上限・停止包絡が認定された設定時のみ `bindPhysical` で実機駆動フレーム生成を結合。 |
| **試運転FW** (`BenchDebug`) | `-DBALANCING_BENCH_BUILD` / `balancing_f446_bench.elf` | `MotorBench` または `SixAxisBench` (`bench/`) | 通常 `Application` や LQR 制御を一切リンクしない短時間パルス試験専用FW。<br>・**単軸 (`MotorBench`)**: 指定した RS06 1台または C620 1台のみ駆動。<br>・**6軸 (`SixAxisBench`)**: RS06×4＋C620×2 を同時短時間駆動。<br>・いずれもハード上限 **0.5 Nm / 0.5 A、最大 200 ms**、毎周期の外部 `permit` 入力、実起動済みIWDG、CAN2非常停止監視を要求。 |
| **PC SIL** (ホスト試験) | ホスト CMake / `g++` (`__arm__` 非定義) | `Application` + `tests/sil/DriveRuntime.cpp` | PC上で本番C++制御コアと4自由度非線形プラント／模擬CANバスを閉ループ結合して検証。SIL用ヘッダは `#if defined(__arm__) #error` で実機ELFへの混入を防止。 |

### 2.2 F303 のビルド構成

| 構成名 | ビルドマクロ | 用途と動作範囲 |
|---|---|---|
| **通常FW** (`Debug` / `Release`) | マクロなし (`productionConfig{}`) | 1 kHz 電源監視・プリチャージ制御の本番経路。既定設定は空（電源出力 Low 固定・CAN未開始・IWDG無効のフェイルクローズ状態）。 |
| **ロジック試験FW** (`LogicBench`) | `-DBALANCING_F303_LOGIC_BENCH` | 48 V主電源を繋がずロジック給電のみで CAN 通信・ADC読取・GPIO入力を確認する構成。`static_assert` により物理電源ON出力とIWDGをコンパイル時に封鎖。 |
| **単体電源試験FW** (`PowerBench`) | `-DBALANCING_F303_POWER_BENCH` | F303単体での電源試験用。`manualStartOnly = true` で自動投入を禁止。固定設定が成立した場合にのみ、明示CAN `POWER_ON` 要求で動作する。既定設定では電源出力・IWDGともに無効。 |

---

## 3. 各基板のソフトウェア内部構造

### 3.1 F446 メイン制御基板 (`firmware/f446/balancing_f446/App/`)

CubeMX生成の `Core/`（`main.c` と割り込みベクタ）と、自作C++17の `App/` を C ABI ブリッジヘッダ（`App/Inc/balancing_*_bridge.h`）で疎結合しています。制御演算・状態機械（`control/`・`ControlCycle`・`RobotSequence`）は STM32 HAL に一切依存せず、PC上でそのまま単体テスト・SIL実行が可能です。

<pre class="mermaid">
flowchart TB
    MAIN["Core/Src/main.c & stm32f4xx_it.c"] -->|"500 Hz TIM7 / 背景poll"| APP["app/application.cpp (Application)"]
    MAIN -->|"CAN / I2C / USB IRQ"| DEV["device/ (CAN1/2・BNO055・USB Host・IWDG・LED)"]
    DEV <--> COMM["communication/ (CanPort・CanRouter・CanTxScheduler・各Codec)"]
    COMM <-->|"観測スナップショット & CAN2サービス"| APP
    APP --> DRIVE["app/DriveRuntime & DriveExecution (駆動実行・停止・期限監視)"]
    DRIVE --> CYCLE["app/ControlCycle (1周期の純粋な演算パイプライン)"]
    CYCLE --> EST["control/estimator/ (StateEstimator・LegKinematics・WheelOdometry)"]
    DEV --> FILT["control/filter/ (ImuAttitudeSource 姿勢フィルタ)"]
    FILT --> APP
    CYCLE --> CTRL["control/controller/ (BalanceControl LQR/VMC・MotorCommand)"]
    CYCLE --> SEQ["app/RobotSequence (DISARMED / ARMING / BALANCING / FAULT)"]
    DRIVE -->|"RS06 250 Hz / C620 500 Hz / 停止優先"| COMM
    MAIN -. "BenchDebugビルド時のみ排他起動" .-> BENCH["bench/ (MotorBench / SixAxisBench)"]
</pre>

- 詳しいモジュール設計 → [F446 ファームウェア設計](design/f446-firmware.md)

### 3.2 F303 電源基板 (`firmware/f303/balancing_f303/App/`)

TIM2 の 1 kHz 更新トリガで ADC1（電流 `IMON`・バッテリ電圧 `VBAT`・駆動バス電圧 `DRIVE_BUS` の3チャネル）を Circular DMA で自動採取し、主ループの `runF303CanCycle()` が毎ミリ秒「換算・保護判定 → CAN要求集約・状態遷移 → GPIO出力前後照合 → CAN状態送信 → IWDG更新」を一貫実行します。

<pre class="mermaid">
flowchart LR
    HW["TIM2 1 kHz + ADC1 DMA / GPIO EXTI / CAN RX"] --> BR["F303InputBridge (採取・主ループ入口)"]
    BR --> CYC["F303CanCycle (周期スナップショット・送信再確認)"]
    CYC --> APP["application::runCycle (1 kHz 統合)"]
    APP --> MON["PowerMonitor (物理値換算・過電圧/低電圧/過電流判定)"]
    MON --> PCAN["PowerCan (ESTOP > OFF > ON 集約・100 ms状態報告生成)"]
    PCAN <--> PCTRL["PowerController (Off / Charging / Overlap / BusCheck / On / Fault)"]
    PCAN --> BIO["BoardIO (出力整合・LED点滅パターン)"]
    BIO --> GPIO["F303BoardGpio (BSRR出力適用・前後安全照合 / Priority 0 BRR即時遮断)"]
    CYC --> PORT["F303CanPort (6 ID完全一致フィルタ・3メールボックス終端監視)"]
    BR --> WDG["F303Watchdog (リセット原因分類・完了証跡照合IWDG更新)"]
</pre>

- 詳しいモジュール設計 → [F303 電源基板ファームウェア設計](design/f303-firmware.md)

### 3.3 Raspberry Pi (`raspberry_pi/src/`)

ROS 2 Jazzy 上の4パッケージで構成され、DDSルータ不要の **Zenoh peer (`rmw_zenoh_cpp`, ローカルループバック固定)** で通信します。F446と同じCANプロトコルCodec（C++ソース）を共有リンクすることで、バイト解釈の不一致を防いでいます。

<pre class="mermaid">
flowchart LR
    BUS["SocketCAN (can0 / can1 / vcan)"] --> RX["ros2_socketcan receiver (use_bus_time=true)"]
    RX -->|"from_can_bus"| NODE["balancing_can (CanReceiveNode / PeerState / OperationGate)"]
    NODE -->|"状態2種・観測8種・操作結果"| WEB["balancing_web (Flask UI / MonitorState)"]
    WEB -->|"子プロセス管理"| BAG["rosbag2 (MCAP記録)"]
    WEB <-->|"HTTP JSON"| BROWSER["開発者ブラウザ (状態監視 / スコープ付き操作)"]
    WEB -. "認定手動速度セッション" .-> MUX["twist_mux (cmd_vel_manual → cmd_vel)"]
    MUX -. "MotionCandidate検査" .-> NODE
    NODE -. "明示許可モード時のみ直接SocketCAN単発送信" .-> BUS
</pre>

- 詳しいパッケージ・起動モード設計 → [Raspberry Pi ソフトウェア設計](design/pi-software.md)

---

## 4. 制御周期と通信レートの一覧

| 処理項目 | 実行主体 | 周期 / 期限 | 備考 |
|---|---|---|---|
| 状態推定・LQR/VMC・状態機械 | F446 (`TIM7` → 主ループ) | **500 Hz (2 ms)** | `BALANCING` 中に周期ギャップ `>= 6 ms`（3周期相当）で `ControlTiming` FAULT |
| RS06 脚4軸 トルク指令 (Type 1) | F446 (`CAN1`) | **250 Hz (4 ms)** | 3個のbxCANメールボックスに旧指令を溜めず、最新世代のみ送信＋終端監視 |
| C620 車輪2軸 電流指令 (`0x200`) | F446 (`CAN2`) | **500 Hz (2 ms)** | 非駆動・停止時はゼロ電流フレームを送出 |
| BNO055 IMU 取得・姿勢フィルタ | F446 (`I2C1` 非同期) | DRDY または 10 ms | 鮮度上限 **50 ms**（超過で `imuReady = false`） |
| センサフィードバック鮮度上限 | F446 (`MotorService` / `PowerBoardService`) | RS06: **30 ms** / C620: **20 ms** / F303電源: **500 ms** | いずれか途絶でインターロック喪失（駆動中は即 FAULT 停止） |
| 電源ADC監視・プリチャージ制御 | F303 (`TIM2` + `ADC1 DMA`) | **1000 Hz (1 ms)** | 未消費周期滞留（`pendingTicks > 1`）時は ISR 内で即 MOSFET OFF |
| `POWER_STATUS` 定期配信 | F303 → F446 / Pi (`CAN2`) | **10 Hz (100 ms)** ＋ 状態変化時即時 | Pi側の状態表示鮮度上限は既定 **500 ms**（観測トピックは **250 ms**） |

---

## 5. 安全設計の全体像（制御ロジックとの境界）

コードを読む際に「制御そのものの計算」と「安全ゲート」を混同しないよう、本システムにかかっている安全機構を3つの層に整理します。

1. **起動時の固定設定ゲート（未測定・未認定での誤起動防止）**
   - F446の `productionRuntimeConfig{}`、試運転の `boardConfig{}`、F303の `productionConfig{}` は、実機測定値が揃うまで既定値を空（`verified = false`）にしています。
   - 部分的な設定漏れ（例：CAN2を有効にしたのにID未設定、電源出力を有効にしたのにIWDG無効など）は起動時の `validRuntimeConnections()` / `startF303Peripherals()` で弾かれ、周期ループへ進みません。
   - F446の `ApplicationObservation::armReadiness` は「なぜ今ARMできないか」を設定不足（`configuration`）と観測不足（`observation`）に分けてビット診断します。
2. **実行時の単一方向ラッチと独立停止経路**
   - 制御演算（`BalanceControl` / `MotorCommand`）の単純なトルク・電流飽和だけでは FAULT にしません。一方、通信途絶・6 ms以上の制御遅延・関節範囲/停止包絡逸脱・電源異常・非常停止が起きた場合は `RobotSequence`（F446）および `PowerController`（F303）が即座に **`FAULT` へラッチ**し、自動復帰しません。
   - F446の停止送信（RS06 Type 4 専用優先枠＋C620 ゼロ電流）は制御フレーム生成関数（`MotorFramePlan`）を経由せず独立して送出されます。`CLEAR_FAULT` は全4軸の無効化応答とFAULT発生後の車輪ゼロ電流送達完了が確認されるまで受理されません。
   - F303は Priority 0 EXTI（過熱・過電流・物理ESTOP）、CAN非常停止受信、ADC異常、周期滞留、CPU例外（HardFault等）の全経路で、1 kHz周期を待たずレジスタ直書き（`GPIOB->BRR`）によりプリチャージ・メイン両MOSFETを同時遮断します。
3. **上位（Raspberry Pi Web UI）のスコープ隔離**
   - 通常監視Launchは**受信専用**（LAN内ブラウザ閲覧可）であり、CAN送信ソケット自体を開きません。
   - 物理CANへ操作や速度を送るモード（`physical_stop_only` / `bench_estop` / `physical_power_bench` / `physical_operation`）はローカルループバック（`127.0.0.1`）限定かつ用途別スコープで許可コマンドを制限し、自動再送を行いません。
