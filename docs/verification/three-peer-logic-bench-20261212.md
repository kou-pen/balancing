# 2026-12-12 三機器ロジックベンチ実機検証

対象仕様: BOARD-F446-001 / BOARD-PI-001 / CTRL-EST-001 / PROTO-PWR-001 / PROTO-REMOTE-001。
関連TODO: T-PROTO-05/06/09/11。受入条件や完了状態は変更しない。

## 構成と制約

F303 LogicBench、F446診断用ELF、amd64開発VM（ROS 2 Jazzy / rmw_zenoh_cpp peer）、USB-CAN 1 Mbps。
主電力・モータは未接続のロジック試験。Raspberry Pi実機ではない。
製品のIMU校正・新規性・ARM条件は未変更。診断用ELFは製品リリースではない。

## 結果

| 項目 | 結果と範囲 |
|---|---|
| F446未設定時のROBOT_STATUS / DWT起動 | 診断ELFで状態報告とリセット復帰を確認。製品差分はレビュー前 |
| I2C | 400 kHz設定レジスタ確認、波形未計測 |
| IMU静止記録 | 1024件、99.716 Hz、間隔8.026–12.455 ms。独立測定の新規性は未証明 |
| IMU動作記録 | 1024件、99.719 Hz、間隔8.019–12.121 ms |
| Yaw回転 | 99.728 Hz、最終相対Yaw積分−42.53°、外部角度真値なし、90°往復の精度合格とはしない |
| 相補フィルタ | 実測オフライン再生、時定数0.25 sは候補のみ。仮静止・仮新規性・センサ座標を使用 |
| 姿勢CAN/Web | 診断専用ID 0x1EE44602–04、各約10 Hz。隔離ROS名前空間でID変換し、19回のWeb値照合PASS。製品姿勢ID送信なし |
| ROS停止要求 | 独立一回限り試験サービスと既存Codec、ros2_socketcan。POWER_OFF accepted、DISARM already in state。非停止要求を拒否。通常Launchの物理送信禁止を維持 |
| PC受信途絶 | 受信ソケットを閉じて再開、3/3 PASS。物理バスは別ソケットで継続確認 |
| ホスト回帰 | CTest 112/112 PASS（姿勢フィルタ→Application→CAN2試験追加後） |

## PC受信途絶の詳細

カーネル受信時刻を保持した受信専用ブリッジから隔離ROS名前空間の既存受信ノード・Web APIへ入力。
ソケットを約1.25秒閉じ、旧キューを廃棄。別ソケットによる監視では途絶中も各基板の状態報告12–13件を受信。
設定鮮度期限は最終正常受信から500 ms。下表はソケットを閉じた時点からの観測値であり、期限そのものの測定ではない。

| 回 | F303 stale [ms] | F446 stale [ms] | 再開から両方fresh [ms] | 電源連番 |
|---|---:|---:|---:|---|
| 1 | 476.2 | 450.8 | 93.4 | 9319→9332 |
| 2 | 423.9 | 500.6 | 76.2 | 9332→9346 |
| 3 | 497.8 | 474.8 | 103.0 | 9346→9359 |

全回で両基板のFAULT報告を維持し、古い状態をfreshに復帰させなかった。
実CAN断線、F303→F446の報告途絶、BALANCING中の保護動作、MOSFET物理遮断は未検証。
管理者権限によるcan0のdown/upは実施していない。

## 証拠の所在

VMの `balancing-bench-operation/build/three-peer-logic/` 配下（ローカル生成物、Git追跡外）。
- `imu-period-probe/observations.json`
- `imu-capture-probe/statistics.json`
- `imu-motion-probe/motion_stats.json`
- `imu-motion-probe/yaw_stats.json`
- `imu-motion-probe/yaw_rotation_check.json`
- `imu-can-probe/physical_can.json`
- `imu-can-probe/ros_live.json`
- `stop-ros-probe/result.json`
- `receive-gap-probe/result.json`
- `status-v3/real_can.json`
- `status-v3/ros/result.json`

製品設定・配線変更・主電力投入は実施していない。診断FWは現在も実機に残る。

## 周期演算の補足（非駆動）

168 MHz、各2048周期。通常の非駆動処理に別の数学fixture（六節リンク、LQR/PD/PI/VMC、指令換算）を追加した計測。Debug -Ogの平均/最大311.24/326.30 us、Release -O2の平均/最大220.45/234.90 us、イベント欠落0。周期外処理・実モータ通信・USB・ばね補償を含むWCETではない。証拠: `control-timing-probe/result.json`, `control-timing-release/result.json`。ユーザー指示により追加性能最適化・負荷計測は優先しない。
