# Raspberry Pi — ROS 2インターフェース

対象：BOARD-PI-001、PROTO-REMOTE-001、PROTO-PWR-001、Issue #110。ROS 2型は#113統合済み。CANのバイト順やIDは既存Codecに従う。状態・物理量の10トピックは[受信ノード](pi-ros-receive.md)で実装（#115統合済み）。操作結果・サービスは[試験モード](pi-ros-operation.md)に限定して接続（レビュー版）。

## ファイル構成

パッケージは [raspberry_pi/src/balancing_interfaces/](https://github.com/kou-pen/balancing/tree/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces) に配置。純粋な型定義だけを持ち、CAN、UI、運転許可の実装は含まない。

| ファイル | 責務 |
|---|---|
| [CMakeLists.txt](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/CMakeLists.txt) | rosidlによるC++・Python型の生成 |
| [package.xml](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/package.xml) | ament/rosidl依存、インターフェースパッケージ登録 |
| msg/ | 状態・物理量・操作結果 |
| srv/ | 明示操作の受付 |

## トピック

表はルート名前空間で起動した場合の名前。ノードは相対名で実装し、必要に応じROSの名前空間・remapで変更する。

| トピック | msgファイル | データ |
|---|---|---|
| /power/status | [PowerStatus.msg](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/msg/PowerStatus.msg) | F303 OFF/PRECHARGE/ON/FAULT、状態フラグ、故障ビット、連番 |
| /robot/status | [RobotStatus.msg](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/msg/RobotStatus.msg) | F446 DISARMED/ARMING/BALANCING/FAULT、操作元、状態フラグ、故障・有効性ビット |
| /robot/attitude | [AttitudeAngle.msg](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/msg/AttitudeAngle.msg) | Pitch・Roll [rad] |
| /robot/attitude_rate | [AttitudeRate.msg](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/msg/AttitudeRate.msg) | Pitch・Roll角速度 [rad/s] |
| /robot/yaw_rate | [YawRate.msg](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/msg/YawRate.msg) | Yaw角速度 [rad/s] |
| /robot/chassis | [ChassisState.msg](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/msg/ChassisState.msg) | 前後位置 [m]、速度 [m/s] |
| /robot/wheel_state | [WheelState.msg](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/msg/WheelState.msg) | 左右車輪角速度 [rad/s] |
| /robot/leg_left | [LegState.msg](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/msg/LegState.msg) | 左脚長 [m]、角度 [rad] |
| /robot/leg_right | 同じLegState.msg | 右脚長 [m]、角度 [rad] |
| /robot/control_target | [ControlTarget.msg](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/msg/ControlTarget.msg) | F446の速度目標 [m/s]、Yaw角速度目標 [rad/s] |
| /robot/operation_result | [OperationResult.msg](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/msg/OperationResult.msg) | 操作応答照合・期限切れ・取消し・送信異常の終端イベント |

状態型にはhas_sample・fresh・sample_age_us・request_pendingを持つ。起動直後にstate=0でもhas_sample=falseならOFF/DISARMEDとみなさない。fresh=falseなら状態は旧値であり操作判断に使用しない。sample_age_usは単調時計の差分。stampはROS発行時刻であり、MCU計測時刻でも絶対単調時刻でもない。受信側は最新の到着からの経過も独立監視する。発行側の停止や通信断で最後のfresh=trueを維持しない。

物理量トピックは、異なるCANフレームを無理に一つの同時観測へ結合しない。新規の有効観測のみを配信し、受信側で個別に期限を判定する。ROS OdometryやIMUのセンサ座標を推定して作らない。FAULTの履歴3部分の再構成は別工程。現在のFAULTビットはRobotStatusで扱う。未割当のビットは生値を保持する。

## サービス

/robot/operate : [Operate.srv](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_interfaces/srv/Operate.srv)

| operation | 内容 |
|---|---|
| POWER_ON / POWER_OFF | F303電源操作 |
| ARM / DISARM / CLEAR_FAULT | F446運転操作 |
| SELECT_SOURCE | F446操作元の明示選択（USB_DUALSENSE / CAN_REMOTE） |
| EMERGENCY_STOP | 応答待ちなしの非常停止候補 |

操作番号はROS側の列挙値で、CAN Register IDとは別。クライアントからCAN ID・要求番号・バイト列を指定させない。速度指令は別経路（twist_mux、型は後続確定）。sourceはSELECT_SOURCE時だけ有効、他は0を要求する。

サービス応答submissionはローカル受付のみ。REJECTEDは引渡しなし、SUBMITTEDは要求番号付き照合開始、SUBMITTED_UNTRACKEDは応答照合なしの引渡し（ESTOPや照合不能時の停止要求に限定）。CAN上の送信完了・受理・状態成立ではない。

SUBMITTEDの操作にはOperationResultの終端イベントを対応づける。MATCHEDの場合だけwire_result（既存ResultCode 0〜5）が有効であり、他はTIMEOUT/CANCELLED/TRANSPORT_ERROR。操作番号・request_idの組で照合する。サービス応答とトピックの到着順は保証されないので、UIは期限付きの照合を行い、旧応答を新規要求の成功にしない。通信断時に結果を得られなければ不明扱いとし、自動再送しない。再起動時の照合セッション、番号枯渇時の運用、タイムアウトの具体値は未解決。

<pre class="mermaid">
sequenceDiagram
    participant UI as Web UI
    participant Node as CANノード（未実装）
    participant MCU as F303/F446
    UI->>Node: Operate（明示操作）
    Node->>Node: 操作許可・番号・引渡し
    Node-->>UI: submission（ローカル受付）
    Node->>MCU: CAN v1要求
    MCU-->>Node: CAN応答
    Node-->>UI: OperationResult（受理結果）
    MCU-->>Node: POWER_STATUS / ROBOT_STATUS
    Node-->>UI: 状態報告（実状態）
</pre>

図は論理契約であり、サービス・CAN応答の厳密な到着順を表さない。操作許可と停止優先は既存仕様を維持し、UIやROS通信がSTM32の保護を置き換えない。受信側のQoS・監視期限・受信鮮度変換と人工フレームによるZenoh通信は[受信ノード](pi-ros-receive.md)で検証。操作受付・候補・終端イベント生成は[試験モード](pi-ros-operation.md)で検証。実送信・vcan結合・実機通信は未実装・未検証。
