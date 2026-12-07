# Pi 手動速度指令の選択と入力鮮度

対象：BOARD-PI-001（PI-04、PI-07）、Issue #110。初期は手動のみ。自律走行・明示切替UIは後続。CANへの接続はまだ行わない。

## 構成

```text
cmd_vel_manual (TwistStamped)
    -> twist_mux (手動入力のみ)
    -> cmd_vel_mux (TwistStamped)
    -> manual_command_guard
    -> cmd_vel (TwistStamped)
```

| ファイル | 責務 |
|---|---|
| [manual_twist_mux.yaml](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_bringup/config/manual_twist_mux.yaml) | 手動入力だけを登録。自律入力は未登録 |
| [ManualCommandGuard.cpp](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_bringup/src/ManualCommandGuard.cpp) | mux出力の生成時刻・数値・座標の検査 |
| [manual_command.launch.py](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_bringup/launch/manual_command.launch.py) | 上記2ノードだけを起動 |

twist_mux 4.5.0の受信時刻によるタイムアウトだけでは、ネットワークやキューで古くなった指令を新規として受け取る可能性があるため、TwistStampedを選択し、後段で元stampを検査する。muxが入力を選択しても、検査を通過するまではcmd_velに発行しない。

## 入力の契約

- 同一ホストのシステム時刻、frame_id=base_link、linear.x [m/s] と angular.z [rad/s]。他の4軸は0。非有限値、不正なstamp、起動以前、未来、期限到達、重複/逆順を拒否する。入力を変換・再刻印しない。
- max_age_ms（読取専用、1〜1000）の初期値は100 ms。mux timeoutも100 ms。時計不連続検出は50 ms timerと各入力時、wall/steady差20 ms超または逆行で旧キューの境界を更新する。過去に受理したstampの上限を保持する。時計補正時の実試験は未実施。
- QoSはguard入出力reliable/volatile/depth1。途絶時に最後の値やゼロをタイマー再送しない。自律トピックからの入力は初期構成で購読しない。復旧後も新規入力だけを通す。自動フォールバックはない。
- 以上はROS入力の検査であり、F446のARM、選択元、中立復帰、トルク制限や通信途絶時の減速の代替ではない。有限値でも機体の安全速度上限は未確定で検査しない。CAN送信境界で独立した鮮度・状態・上限検査が必要。ROS非依存の `MotionCandidate` を人工試験用として追加し、既存Codecへ変換する。明示試験モードのROS購読を接続した。CAN送信には未接続。詳細は[検証記録](../verification/pi-motion-candidate-host.md)。別ホストの時計、発行元認証、小さい時計補正、実際の遅延分布は未検証。

## 速度候補へのROS接続（試験のみ）

`balancing_can_receive` の起動時に `enable_motion_test=true` と人工の正の速度上限 `motion_test_max_speed_mps` / `motion_test_max_yaw_rad_s` を明示した場合のみ、`cmd_vel` を購読し `motion_frame_candidate` を発行する。既定は無効、上限の既定0も候補生成を拒否する。候補は入力stampを保存し、操作用候補とは別トピック。実CAN senderには接続しない。

同一ホストのシステム時刻から単調時計へ切り上げ換算し、重複stamp・古い指令・他座標を拒否する。状態期限切れ、操作元/運転状態切替、操作要求・受信異常、候補consumer消失時に旧入力を失効させる。試験値・通信断時の振る舞いはF446の実機安全判定を代替しない。[結合検証](../verification/pi-ros-motion-host.md)。

## 検証

Balancing VMに導入済みのJazzy / twist_mux 4.5.0を使用。試験は独立loopback Zenohで実ノード2個に人工TwistStampedを与え、cmd_velを観測する。実CAN、vcan、モータ、操作サービスを起動しない。[検証記録](../verification/pi-manual-mux-host.md)。

手動Launchもrmw_zenoh_cppのrouterなしpeer方式を使用する。CAN接続・Web UIをまとめた全体起動は後続とする。従来のrouter利用の試験記録は当時の構成を示す。
