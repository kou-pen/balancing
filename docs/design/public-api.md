# フォルダ別コード案内（F446・F303・Raspberry Pi）

> 2026-12-21の注記: 本書の基準は2026-12-07のmaster b317479です。「全98 Appファイル」「46本の.cpp」などの数は、その後の統合・追加（六節リンク候補、6軸ベンチ等）を反映していない可能性があります。現状はDoxygenのフォルダ一覧で確認してください。

全体を2026-12-07のmaster b317479で確認。F446の詳細表のソースリンクは同コミットに固定。現行コードはDoxygen左側のフォルダ一覧から参照する。全98 Appファイルの所在はこのページとDoxygenの実フォルダ一覧で確認できます。旧tests/sil/DriveCycleの2ファイルはAppのDriveExecutionへ移設しました。

## 1. ディレクトリ

```text
firmware/f446/balancing_f446/
├─ Core/          CubeMX生成 main.c・IRQ・HAL初期化
├─ Drivers/       STM32 HAL / CMSIS
├─ Middlewares/   ST USB Hostライブラリ
└─ App/           自作C++17（Inc=宣言、Src=実装）
   ├─ Examples/  コメント例
   ├─ Inc/        C ABIブリッジとbalancing/以下の宣言
   └─ Src/balancing/
      ├─ app/              周期・状態・機器集合
      ├─ bench/            別ビルドの単軸試運転
      ├─ communication/
      │  ├─ can/           ポート・配送・調停・Codec
      │  └─ usb/           HIDプロトコル
      ├─ control/
      │  ├─ controller/    LQR・VMC・最終指令換算
      │  ├─ estimator/     脚・車輪・機体状態
      │  └─ filter/        姿勢フィルタ
      └─ device/           HAL接続・モータ個体
```

Inc側には同名の機能フォルダと、ヘッダーだけのcore/があります。Appの自作実装は46本の.cpp、旧.cは0本。Core/Drivers/MiddlewaresのCコードは別です。

## 2. 最初に追うべきファイル

| 目的 | 起点 | 次に読む場所 |
|---|---|---|
| 起動処理 | Core/Src/main.c | application.cpp または f446_motor_bench_runtime.cpp |
| 制御周期 | application.cpp | DriveRuntime.cpp → DriveExecution.cpp（明示設定時）→ ControlCycle.cpp |
| 車輪原点の明示再設定 | application.cpp の resetApplicationWheelReference | f446_can1_runtime.cpp → CanPort / MotorService → StateEstimator |
| ARM準備・不足設定 | application.cpp の inspectArmConfiguration / inspectArmObservations | DriveRuntime.hpp、ApplicationObservation.hpp |
| 運転許可・FAULT | RobotSequence.cpp | MotorService.cpp、Rs06Motor.cpp |
| CAN受信・送信 | f446_can1_runtime.cpp | CanPort.cpp → CanRouter.cpp、CanTxScheduler.cpp |
| 数学処理 | ControlCycle.cpp | StateEstimator.cpp、BalanceControl.cpp、MotorCommand.cpp |

[処理順序の図](../diagrams.md) と合わせて読むと、どの順に呼ばれるか確認できます。以下のファイル名は基準コミットのGitHubソースへのリンクです。オフラインのDoxygenでは左側の firmware/ → f446/ → balancing_f446/ → App/ → Inc/ または Src/ から同じファイルを開けます。実際の引数・戻り値はヘッダーのDoxygenを参照してください。

## 3. フォルダ別ファイル一覧

パスは App/Inc/balancing/ と App/Src/balancing/ を基準とします。対応する実装が別名の場合も実ファイルを示します。「ヘッダー内」は独立した.cppを持たない型または実装です。

### app/ — 周期・安全状態・サービス管理

通常FWの固定設定入口は `App/Inc/balancing/app/F446RuntimeConfig.hpp`。Application・CAN・IMU・USB・IWDGの設定を集約し、起動前に接続整合を検査する。HALハンドルは起動時に別途渡す。既定は未有効化、実機非ゼロ生成境界は未接続。

| 宣言 | 実装 | 責務 |
|---|---|---|
| [ApplicationObservation.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/ApplicationObservation.hpp) | [application.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/application.cpp) | 非駆動周期の入力・状態・停止送信・診断コピー、明示原点再設定 |
| [Can2ServiceLink.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/Can2ServiceLink.hpp) | [Can2ServiceLink.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/Can2ServiceLink.cpp) | 自作CAN2の起動設定検査・受信・周期入力・応答・配信契約 |
| [ControlCycle.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/ControlCycle.hpp) | [ControlCycle.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/ControlCycle.cpp) | 時刻付き観測・状態機械・数学制御を1周期で処理する契約 |
| [CycleHealthMonitor.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/CycleHealthMonitor.hpp) | [CycleHealthMonitor.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/CycleHealthMonitor.cpp) | 開始番号・完了証跡の照合、IWDG更新境界 |
| [DiagnosticsService.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/DiagnosticsService.hpp) | [DiagnosticsService.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/DiagnosticsService.cpp) | 診断イベント・固定領域・送信進捗 |
| [DriveRuntime.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/DriveRuntime.hpp) | [DriveRuntime.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/DriveRuntime.cpp) | 周期実行・送信終端・CAN所有者結合の共通契約 |
| [DriveExecution.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/DriveExecution.hpp) | [DriveExecution.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/DriveExecution.cpp) | 共通周期実行、駆動要求・停止・周期送信の接続 |
| [DualSenseService.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/DualSenseService.hpp) | [DualSenseService.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/DualSenseService.cpp) | USB報告連続性、操作イベントと長押し判定 |
| [MotorCanLink.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/MotorCanLink.hpp) | [MotorCanLink.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/MotorCanLink.cpp) | 機器報告・RS06停止/有効化の配送、MotorPeriodicTxによる共通周期送信管理 |
| [MotorService.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/MotorService.hpp) | [MotorService.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/MotorService.cpp) | RS06のARM・停止と、脚・車輪6軸の周期観測をまとめるAPI |
| [PowerBoardService.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/PowerBoardService.hpp) | [PowerBoardService.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/PowerBoardService.cpp) | 電源報告の受信API・生メタデータ・500ms期限・故障保持 |
| [RemoteControlService.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/RemoteControlService.hpp) | [RemoteControlService.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/RemoteControlService.cpp) | 操作元・設定・サンプル・目標型と操作管理API |
| [RobotSequence.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/RobotSequence.hpp) | [RobotSequence.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/RobotSequence.cpp) | 運転状態、FAULT、要求と結果の公開型 |
| [StatusIndicator.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/app/StatusIndicator.hpp) | [StatusIndicator.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/StatusIndicator.cpp) | 状態別の論理表示パターン |

### control/controller/ — LQR・VMC・脚長/Roll/Yaw・指令換算

| 宣言 | 実装 | 責務 |
|---|---|---|
| [BalanceControl.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/control/controller/BalanceControl.hpp) | [BalanceControl.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/control/controller/BalanceControl.cpp) | LQR・LegPD/RollPD・VMC・Yaw PIの数値合成API |
| [MotorCommand.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/control/controller/MotorCommand.hpp) | [MotorCommand.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/control/controller/MotorCommand.cpp) | RS06・C620の6軸独立換算設定と数学プレビューAPI |

### control/estimator/ — 機構・車輪・状態推定

| 宣言 | 実装 | 責務 |
|---|---|---|
| [LegKinematics.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/control/estimator/LegKinematics.hpp) | [LegKinematics.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/control/estimator/LegKinematics.cpp) | 2入力閉リンクの脚状態と数学fixtureの公開契約 |
| [StateEstimator.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/control/estimator/StateEstimator.hpp) | [StateEstimator.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/control/estimator/StateEstimator.cpp) | IMU・RS06・車輪の同一周期スナップショットAPI |
| [WheelOdometry.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/control/estimator/WheelOdometry.hpp) | [WheelOdometry.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/control/estimator/WheelOdometry.cpp) | C620左右の位置・速度換算と原点リセットの公開契約 |

### control/filter/ — 姿勢推定

| 宣言 | 実装 | 責務 |
|---|---|---|
| [ImuAttitudeSource.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/control/filter/ImuAttitudeSource.hpp) | [ImuAttitudeSource.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/control/filter/ImuAttitudeSource.cpp) | 新規IMU測定と姿勢フィルタ |

### communication/ — フレーム変換・送受信

| 宣言 | 実装 | 責務 |
|---|---|---|
| [C620Codec.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/C620Codec.hpp) | [C620Codec.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/C620Codec.cpp) | C620の電流フレーム・フィードバックの型とAPI |
| [Rs06Codec.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/Rs06Codec.hpp) | [Rs06Codec.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/Rs06Codec.cpp) | RS06通信の状態型とフレーム変換の宣言 |

### communication/can/ — CANポート・配送・送信調停・プロトコル

| 宣言 | 実装 | 責務 |
|---|---|---|
| [Can2FilterPlan.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/can/Can2FilterPlan.hpp) | [Can2FilterPlan.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/can/Can2FilterPlan.cpp) | CAN2の32bit Listフィルタ構成と生成API |
| [CanPort.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/can/CanPort.hpp) | [CanPort.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/can/CanPort.cpp) | 1バスの送受信、IRQ、メールボックスと共通DWT時計のAPI |
| [CanRouter.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/can/CanRouter.hpp) | [CanRouter.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/can/CanRouter.cpp) | CANイベントの交互回収と配送API・CAN2自作通信6分類 |
| [CanTxScheduler.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/can/CanTxScheduler.hpp) | [CanTxScheduler.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/can/CanTxScheduler.cpp) | 対象別の停止要求、通常FIFO、周期送信、受付と終端の照合API |
| [CanTypes.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/can/CanTypes.hpp) | ヘッダー内 | フレーム、トークン、送信結果、IRQイベントの共通型 |
| [DiagnosticsCodec.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/can/DiagnosticsCodec.hpp) | [DiagnosticsCodec.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/can/DiagnosticsCodec.cpp) | 診断と設定読み出し19種類の型と公開API |
| [MotorFramePlan.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/can/MotorFramePlan.hpp) | [MotorFramePlan.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/can/MotorFramePlan.cpp) | SIL専用Type1×4＋C620共通0x200の符号化計画 |
| [PowerBoardCodec.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/can/PowerBoardCodec.hpp) | [PowerBoardCodec.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/can/PowerBoardCodec.cpp) | 電源状態・要求・応答と非常停止の公開API |
| [ProtocolId.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/can/ProtocolId.hpp) | [ProtocolId.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/can/ProtocolId.cpp) | CAN2 v1のID構造と固定許可リストの公開API |
| [ProtocolPayload.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/can/ProtocolPayload.hpp) | [ProtocolPayload.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/can/ProtocolPayload.cpp) | Big endianの整数・float32変換API |
| [RemoteControlCodec.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/can/RemoteControlCodec.hpp) | [RemoteControlCodec.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/can/RemoteControlCodec.cpp) | 運動指令・操作要求・応答の公開API |

### communication/usb/ — USB HID報告・descriptor

| 宣言 | 実装 | 責務 |
|---|---|---|
| [DualSenseProtocol.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/communication/usb/DualSenseProtocol.hpp) | [DualSenseProtocol.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/communication/usb/DualSenseProtocol.cpp) | 非Boot HID descriptor・操作報告の型と検査 |

### device/ — HAL接続・個別機器

| 宣言 | 実装 | 責務 |
|---|---|---|
| [Bno055.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/device/Bno055.hpp) | [Bno055.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/Bno055.cpp) | ACCGYRO取得とDRDY・時間窓 |
| [C620Motor.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/device/C620Motor.hpp) | [C620Motor.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/C620Motor.cpp) | C620 1軸の受信順累積・連続性・鮮度のAPI |
| [F446UsbHostPort.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/device/F446UsbHostPort.hpp) | [f446_usb_host_port.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/f446_usb_host_port.cpp) | 基板設定と明示Host起動 |
| [F446Watchdog.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/device/F446Watchdog.hpp) | [F446Watchdog.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/F446Watchdog.cpp) | IWDG固定設定・起動診断とC ABI |
| [I2cPort.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/device/I2cPort.hpp) | [I2cPort.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/I2cPort.cpp) | 非同期I2C転送の契約 |
| [ImuObservation.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/device/ImuObservation.hpp) | [f446_imu_runtime.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/f446_imu_runtime.cpp) | 姿勢の周期読取API |
| [IndicatorOutput.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/device/IndicatorOutput.hpp) | ヘッダー内 | GPIO極性、LED・RGB・ブザー出力 |
| [MotorObservation.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/device/MotorObservation.hpp) | [f446_can1_runtime.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/f446_can1_runtime.cpp) | 6軸観測コピー・回収番号・故障保持・停止専用設定、原点切替境界 |
| [Rs06Motor.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/device/Rs06Motor.hpp) | [Rs06Motor.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/Rs06Motor.cpp) | RS06 1軸の有効化、停止、状態報告のAPI |
| [StatusIndicatorPort.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/device/StatusIndicatorPort.hpp) | [StatusIndicatorPort.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/StatusIndicatorPort.cpp) | RGB・ブザー出力と出力失敗診断 |
| [UsbHostPort.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/device/UsbHostPort.hpp) | [UsbHostPort.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/UsbHostPort.cpp) | 接続世代・転送連番・期限の契約 |
| — | [f446_indicator_output.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/f446_indicator_output.cpp) | 生成GPIO割当と出力ラッチ照合 |

### bench/ — 通常運転と独立した単軸試運転

| 宣言 | 実装 | 責務 |
|---|---|---|
| [MotorBench.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/bench/MotorBench.hpp) | [MotorBench.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/bench/MotorBench.cpp) | 単軸試運転の開始・停止・周期内操作 |
| — | [f446_motor_bench_runtime.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/bench/f446_motor_bench_runtime.cpp) | 試運転専用CANの初期化・フィルタ・周期・IRQ |

### core/ — 共通の小さな状態機械基底

| 宣言 | 実装 | 責務 |
|---|---|---|
| [StateMachine.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing/core/StateMachine.hpp) | ヘッダー内 | 状態機械で共用する型付きの状態保持 |

### Inc/ — 生成Cコードとの境界

| C ABI | 対応実装 | 役割 |
|---|---|---|
| [balancing_app_bridge.h](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing_app_bridge.h) | [application.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/app/application.cpp) | 生成Cコードからアプリに入る初期化（成否を返す）・周期通知と周期診断API |
| [balancing_f446_bench_bridge.h](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing_f446_bench_bridge.h) | [f446_motor_bench_runtime.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/bench/f446_motor_bench_runtime.cpp) | 試運転専用ビルドの起動・周期・IRQ入口 |
| [balancing_f446_can1_bridge.h](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing_f446_can1_bridge.h) | [f446_can1_runtime.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/f446_can1_runtime.cpp) | CAN1/2の起動、IRQ取り込み、共通イベント回収のC API |
| [balancing_f446_imu_bridge.h](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Inc/balancing_f446_imu_bridge.h) | [f446_imu_runtime.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f446/balancing_f446/App/Src/balancing/device/f446_imu_runtime.cpp) | BNO055 I2C起動・背景回収・I2C/DRDYイベントのC ABI |

IWDGのC ABIはF446Watchdog.hppに同居。GPIOアダプタの宣言はStatusIndicatorPort.hppにあり、実装はf446_indicator_output.cppです。生成Coreを移動・編集する必要はありません。

## 4. App外のファイル

| パス | 何を調べるか |
|---|---|
| firmware/f446/balancing_f446/Core/Src/main.c | 初期化・周期の実行要求・主ループ |
| firmware/f446/balancing_f446/Core/Src/stm32f4xx_it.c | CAN、I2C、USBなどの割り込み入口 |
| firmware/f446/balancing_f446/balancing_f446.ioc | CubeMXの周辺回路・ピン・クロック |
| tests/sil/DriveRuntime.cpp、DriveSil.hpp | PCでだけ使う人工設定・フレーム生成境界。DriveRuntimeExecutionを通常FWと共用 |
| tests/test_f446_stop_output.cpp | #88の実製品停止専用実装を模擬CANで検証 |
| tests/test_f446_bench_runtime.cpp | 独立試運転の起動・停止検証 |
| tools/run_host_tests.py | 通常/UBSanホスト試験 |
| tools/simulation_web.py / simulation_web.html | [CAD候補・LQR設計Web](../research/simulation-web.md)。実機操作Webとは別 |
| tools/gain_schedule.py / physical_candidate.py / linear_sim.py | [力学候補・LQR・ゲイン補間](../research/gain-scheduling-web.md)。実機認定なし |
| tools/run_sixbar_closed_loop.py / build_f446_math_timing_probe.py | [統合SIL・非駆動DWT計測候補](../research/sixbar-integration-candidate.md) |
| tools/fixed_gain_sensitivity.py / tune_fixed_gain.py / stop_reference_candidate.py | [固定ゲイン感度・走行・停止候補](../research/sixbar-integration-candidate.md) |
| tools/regenerate_cubeide_f446.py | ARM管理ビルド・ELF検査 |

## 5. 詳細設計

[データ所有権](data-model.md) ／ [観測](observation-snapshot.md) ／ [CAN送信調停](can-scheduler.md) ／ [モータ・試運転](motor-layer.md) ／ [制御数学](../software-core.md)。

整理前の全API設計記録は [Git履歴の固定版](https://github.com/kou-pen/balancing/blob/cb3abeda89acdbcb08fd9890735f2b8c95ed9d83/docs/design/public-api.md) に残しています。過去の受入・検証記録は [verification/](../verification/index.md) から参照できます。

## 6. F303電源基板

`firmware/f303/balancing_f303/App/{Inc,Src}/balancing/power/` に電源論理コアとHAL境界を収録。

| ファイル | 責務 |
|---|---|
| [PowerController.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f303/balancing_f303/App/Inc/balancing/power/PowerController.hpp) | 論理入力・設定・出力・公開API |
| [PowerController.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f303/balancing_f303/App/Src/balancing/power/PowerController.cpp) | 電源状態、充電判定、切替、停止・復帰 |
| [PowerMonitor.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f303/balancing_f303/App/Inc/balancing/power/PowerMonitor.hpp) | ADC生値、校正・保護設定、観測出力の契約 |
| [PowerMonitor.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f303/balancing_f303/App/Src/balancing/power/PowerMonitor.cpp) | ADC換算、観測期限、電圧・持続過電流判定 |
| [PowerCan.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f303/balancing_f303/App/Inc/balancing/power/PowerCan.hpp) | 周期受信バッチ、操作応答・状態報告候補、公開API |
| [PowerCan.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f303/balancing_f303/App/Src/balancing/power/PowerCan.cpp) | 要求優先順位、既存Codec共用、状態報告の生成 |
| [BoardIO.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f303/balancing_f303/App/Inc/balancing/power/BoardIO.hpp) | 出力直前の安全条件・論理出力・公開API |
| [BoardIO.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f303/balancing_f303/App/Src/balancing/power/BoardIO.cpp) | 出力要求の整合確認・LED表示 |
| [application.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f303/balancing_f303/App/Inc/balancing/power/application.hpp) | 周期入力・出力適用接続点・周期結果 |
| [application.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/firmware/f303/balancing_f303/App/Src/balancing/power/application.cpp) | 4モジュールの周期統合、送信候補とIWDG更新許可 |
| `F303IrqGuard.hpp` | Cortex-M4 `BASEPRI` による排他制御（優先度 0 EXTI を非遮断） |

BoardIOとapplicationの論理部分を実装。CubeMX生成Core/Driversと既存Appを統合した入力検証用構成は#136で統合済み。`F303CanPort.hpp/.cpp` は電源CAN専用のフィルタ・FIFO採取・受信バッチと停止イベント保持・送信候補のHAL受付を担当（#137統合済み）。[CAN HAL検証](../verification/f303-can-port-host.md)。`F303CanCycle.hpp/.cpp` は周期スナップショットの受け渡し、出力適用後の送信再確認、既存メールボックス取消要求を担当（#138統合済み）。[CAN周期統合検証](../verification/f303-can-cycle-host.md)。`F303CanPort::serviceTx()` はメールボックスごとのTX終端・期限・取消を回収する（#139統合済み）。[TX終端検証](../verification/f303-can-tx-host.md)。`App/Inc/balancing_f303_bridge.h` がC/C++境界、`App/Src/balancing/power/F303InputBridge.cpp` がADC DMA完了・TIM2通知・CAN IRQの採取とCAN周期入口の呼出しを担当。`F303Watchdog.hpp/.cpp` はIWDGの一回限りの起動判断、RCCリセット原因保存、正常周期完了後の再確認と更新を担当（#140統合済み、[IWDG検証](../verification/f303-watchdog-host.md)）。`F303BoardGpio.hpp/.cpp` はV3の安全入力・短いLowパルス保持・両EN LowとLEDを担当（#141統合済み、[回路照合とGPIO検証](../verification/f303-board-gpio-host.md)）。BUS READYの論理遷移は#142統合済み。能動出力のBSRR適用、直前/直後の再確認と異常時OFFを#143で統合（[GPIO出力検証](../verification/f303-gpio-commit-host.md)）。`F303Startup.hpp/.cpp` は固定設定、周辺開始順序、起動失敗時の停止を担当し、ブリッジは適用証跡をCAN送信/IWDG更新の最終確認に渡す（レビュー版、[起動経路検証](../verification/f303-runtime-startup-host.md)）。既定設定ではCANフィルタのみ設定、電源ON・CAN開始・IWDG開始は禁止。[生成プロジェクト検証](../verification/f303-cube-project-host.md)。STM32CubeF3のARMリンク試験は[開発環境検証](../verification/f303-cube-environment.md)を参照。将来構成と決定理由は[F303仕様](../specs/boards/f303_power.md)、試験は[Controller](../verification/f303-power-controller-host.md)・[Monitor](../verification/f303-power-monitor-host.md)・[PowerCan](../verification/f303-power-can-host.md)・[BoardIO](../verification/f303-board-io-host.md)・[application](../verification/f303-application-host.md)の検証記録を参照。

## 7. Raspberry Pi — パッケージ別ファイル一覧

基準パスは raspberry_pi/src/。C++の宣言・実装はDoxygenのソースページから、Python・Launch・設定・Web資産は左側の実フォルダページから参照できる。

### balancing_interfaces/

| 場所 | 内容 |
|---|---|
| msg/ | PowerStatus、RobotStatus、姿勢・角速度・車輪・脚・機体状態・目標、OperationResult（10型） |
| srv/Operate.srv | 電源・運転の明示操作7種類、受付結果。状態成立は別報告 |
| CMakeLists.txt / package.xml | rosidl型生成・依存 |

[全型・トピック・単位](pi-ros-interfaces.md)。

### balancing_can/

| 宣言・実装 | 責務 |
|---|---|
| [CanPeer.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_can/include/balancing/pi/CanPeer.hpp) / [CanPeer.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_can/src/CanPeer.cpp) | CAN v1フレームの型・宛先・DLC検査と復号、既存Codec共用 |
| [PeerState.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_can/include/balancing/pi/PeerState.hpp) / [PeerState.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_can/src/PeerState.cpp) | 状態鮮度・要求番号・応答の照合 |
| [OperationGate.hpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_can/include/balancing/pi/OperationGate.hpp) / [OperationGate.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_can/src/OperationGate.cpp) | 既存操作条件の検査、CAN送信候補の生成 |
| [MotionCandidate.hpp](https://github.com/kou-pen/balancing/blob/fd60de6/raspberry_pi/src/balancing_can/include/balancing/pi/MotionCandidate.hpp) / [MotionCandidate.cpp](https://github.com/kou-pen/balancing/blob/fd60de6/raspberry_pi/src/balancing_can/src/MotionCandidate.cpp) | 人工試験用の速度入力の鮮度・範囲・状態検査とCAN候補変換。ROS送信未接続 |
| [CanReceiveNode.cpp](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_can/src/CanReceiveNode.cpp) | ROS受信、状態・観測発行、明示試験モードの操作受付・終端照合・速度候補発行 |
| CMakeLists.txt / package.xml | amentビルド、共通Codec・ROS依存 |

[受信設計](pi-ros-receive.md) ・ [操作受付設計](pi-ros-operation.md)。実CAN送信は未接続。

### balancing_bringup/

| ファイル | 責務 |
|---|---|
| config/manual_twist_mux.yaml | 手動入力の選択（`cmd_vel` へ直接出力）。自律入力・自動フォールバックなし |
| launch/manual_command.launch.py | `twist_mux` 起動、Zenoh peer 環境（親 URI 変数解除含む） |
| launch/monitor.launch.py | 受信変換とWeb監視・記録の起動、Zenoh peer 環境、SocketCAN エラーマスク設定 |
| CMakeLists.txt / package.xml | Launch・設定のインストール |

[手動mux](pi-manual-mux.md) ・ [監視Launch](../development/pi-monitor-launch.md)。#127でSocketCAN受信を追加済み。受信成功側は未検証。

### balancing_web/

| ファイル（balancing_web/以下） | 責務 |
|---|---|
| [monitor.py](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_web/balancing_web/monitor.py) | rclpy購読、HTTP、各モジュールの起動・受付 |
| [state.py](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_web/balancing_web/state.py) | 最新の状態・観測を保持し、期限切れの値を無効化 |
| [recorder.py](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_web/balancing_web/recorder.py) | 記録トピック一覧・独立rosbag2プロセス・保存先・容量・終了 |
| [operation_test.py](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_web/balancing_web/operation_test.py) | 人工フレーム試験用のROSサービス・結果照合 |
| [manual_input_test.py](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_web/balancing_web/manual_input_test.py) | 正規化入力の試験セッション・期限管理、明示結合試験の一回限りの入力引渡し |
| templates/index.html | 状態・観測・記録・試験パネルの構造 |
| static/monitor.js | HTTP取得、鮮度表示、記録・試験入力の画面処理 |
| static/monitor.css | PC・モバイル表示 |
| __init__.py | Pythonパッケージ |

外側のsetup.py・setup.cfg・package.xml・resource/は実行入口、資産配置、ROS登録と依存のためのファイル。

[Web監視](pi-web-monitor.md) ・ [記録](pi-web-recording.md) ・ [試験操作](pi-web-operation.md) ・ [非駆動入力](pi-web-input-test.md) ・ [LAN接続](../development/pi-remote-monitor.md)。
