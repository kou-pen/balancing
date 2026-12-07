# Pi ROS 2操作受付の検証（2026-12-07）

対象：BOARD-PI-001、BEHAV-001、PROTO-PWR-001、PROTO-REMOTE-001、Issue #110。master 8a4cf10（#115統合）。Balancing VM Ubuntu 24.04.4 amd64、ROS 2 Jazzy、rmw_zenoh_cpp 0.2.13。通常は受信専用、試験用候補を別トピックへ発行する。[設計](../design/pi-ros-operation.md)。

## 試験

- tests/test_pi_operation_gate.cpp：電源4状態×運転4状態×操作元2の32組合せ、非停止4種、停止3種、不正入力・故障ビット・鮮度・応答待ち、固定CAN IDとDLC・Big endian番号を検査。
- tests/test_pi_ros_operation.py：独立loopback Zenoh、専用名前空間で人工状態報告・操作サービス・候補・人工応答・終端結果を検査。SocketCANノードは起動せず、can0/vcan0を開かない。既存受信試験も通常モードで再実行。

| 試験 | 結果 |
|---|---|
| colcon 2 packages | PASS（70bc245f7f07412d） |
| CTest全体 | PASS 92/92（45dc3d44ad414066） |
| ROS受信回帰（通常モード） | PASS |
| 7操作候補、状態条件、不正入力、consumerなし拒否 | PASS |
| 応答種別/番号照合、重複拒否、状態報告との分離 | PASS |
| 別宛先の停止優先、ESTOP、旧応答取消し | PASS |
| 期限切れ、エラー・consumer消失、再送なし、番号単調増加 | PASS |
| 通常・UBSan全回帰 | PASS（76a3344699e94813） |
| 仕様整合・Doxygen・差分検査 | PASS（13仕様、7 TODO、135 Markdown、599 API参照、ソース・文書リンク確認） |
| 65535回受付を伴うROS番号枯渇試験、時計変更、実SocketCAN/vcan、実機 | NOT_RUN |

初回ROS実通信（受信・操作各5試験群）job ac52b6b974024a48。最終受信回帰と操作試験2回の再現もPASS（76fd2787eaee4012）。試験期限800 msは実機用ではない。今回の事前条件は試験用候補であり実機側の安全条件を変更しない。CAN v1の再起動前応答識別、物理送信の滞留・完了、ROS発行元の真正性、エラー通知の実バス到達は未解決。実機送信・速度指令・UI・Launchは未接続。既存PeerStateの番号周回拒否の単体試験は維持。

再現：
```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base build/pi-ros/log build --base-paths raspberry_pi/src --build-base build/pi-ros/build --install-base build/pi-ros/install --symlink-install
source build/pi-ros/install/setup.bash
python3 tests/test_pi_ros_receive.py
python3 tests/test_pi_ros_operation.py
```
