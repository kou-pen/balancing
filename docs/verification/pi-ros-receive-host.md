# Pi ROS 2 CAN受信ノードの検証（2026-12-07）

対象：BOARD-PI-001、PROTO-PWR-001、PROTO-REMOTE-001、Issue #110。#114統合後master 67d965d。Balancing VM Ubuntu 24.04.4 amd64 / ROS 2 Jazzy / rmw_zenoh_cpp 0.2.13 / ros2_socketcan 1.4.0。実装 [CanReceiveNode.cpp](../../raspberry_pi/src/balancing_can/src/CanReceiveNode.cpp)、[設計](../design/pi-ros-receive.md)。

## 実行

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base build/pi-ros/log build --base-paths raspberry_pi/src --build-base build/pi-ros/build --install-base build/pi-ros/install --symlink-install
source build/pi-ros/install/setup.bash
python3 tests/test_pi_ros_receive.py
```

テストは既定Zenoh設定の接続先を一時的な127.0.0.1ポートに変更し、独立router・domain 177・プロセス固有名前空間で起動。can_msgs/FrameをROSトピックに直接発行する。can0、vcan0、ros2_socketcan送信/受信ノード、実機制御は使用しない。終了時にテストノードとrouterを停止する。試験期限は状態600 ms・観測300 msで、実機用閾値ではない。

| 試験 | 結果 |
|---|---|
| colcon C++ビルド・インストール | PASS（2 packages、job 48db95342c624b21） |
| 未観測状態、送信/操作endpointなし | PASS |
| F303/F446独立状態、全フィールド、旧/未来/重複、未照合応答拒否 | PASS |
| 全8観測トピック、標準/RTR/DLC/NaN/古い観測拒否 | PASS |
| ESTOP/エラーによる失効、旧キュー拒否、復帰、通信途絶 | PASS |
| 実受信相当時刻の経過、独立期限 | PASS |
| CTest全体 | PASS 91/91（job 047bf1ea7e404690） |
| 通常・UBSan全回帰 | PASS（job b1e6980ebeed416a） |
| 仕様整合・Doxygen | PASS（13仕様、7 TODO、133 Markdown、591 API参照、ソース・文書リンク確認） |
| 実SocketCAN/vcan、実際の時計補正、arm64、実機 | NOT_RUN |

ROS試験のjobは c67aa230599a4d3a（初期4項目）と98a972b42ea649bc（追加期限試験を含む全5項目）。ros2_socketcan 1.4.0のソース（tag 1.4.0、e2aa814934ee26fa1039aa156ebe9ff8877acdac）でfrom_can_busの型、use_bus_time=true時のSIOCGSTAMP由来のstamp、publish queue 500を確認。実バス時刻精度、QoS性能、受信欠落通知、実機通信は未検証。時計補正を実施しない。操作サービス、送信、照合済み操作結果は後続工程。監視用の初期パラメータ・QoS・時計不連続判定は実装判断であり、実機保護閾値ではない。
