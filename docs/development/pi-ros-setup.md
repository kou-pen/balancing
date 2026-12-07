# Pi / 開発VMのROS 2 Jazzy環境構築

対象：Ubuntu 24.04 LTS (noble)、amd64（開発VM）またはarm64（Raspberry Pi）。Raspberry Pi OS/Debian、Ubuntu 22.04にはそのまま適用しない。Pi実機のOSは未確認。スクリプトは [tools/setup_pi_ros_jazzy.sh](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/tools/setup_pi_ros_jazzy.sh)。

## 実行

リポジトリのルートで通常ユーザーとして実行する。sudoパスワードはユーザーが端末で入力する。スクリプト全体をsudoで起動しない。

```bash
bash tools/setup_pi_ros_jazzy.sh --plan
bash tools/setup_pi_ros_jazzy.sh --build
```

--buildは依存導入、rosdep初期化・更新、環境検査、現在のPiパッケージのcolcon build、生成したPython型のimport確認まで行う。依存導入のみならオプションなし、導入状態の確認のみなら--check。失敗時は終了コード非0、エラーを無視せず停止する。再実行時はインストール済みのAPTソースパッケージを保持し、APTが既存依存を再利用する。パッケージの全バージョンを固定した再現イメージではない。

| 構成 | 導入対象 |
|---|---|
| 基本 | ROS 2 Jazzy ros-base、rclcpp/rclpy、Launch、ament_cmake、rosidl、builtin/geometry_msgs |
| ミドルウェア | rmw_zenoh_cpp |
| CAN | ros2_socketcan、ros2_socketcan_msgs、can_msgs、can-utils、iproute2 |
| 指令選択 | twist_mux |
| 記録 | rosbag2、rosbag2_py、MCAP |
| 開発 | colcon、rosdep、G++、CMake、Git、pytest、Doxygen |
| Python Web | Flask（Web監視・記録に採用済み） |

ROSのAPTソースは公式 [ros-apt-source release 1.3.0](https://github.com/ros-infrastructure/ros-apt-source/releases/tag/1.3.0) のnoble用パッケージを使用する。SHA-256を検査し、APTの署名検証を無効化しない。既存ROS APTソースが導入済みなら置換しない。Ubuntu universeを有効にし、全システムのupgradeはしない（APTが依存関係として必要な更新を行う可能性はある）。APT・rosdep用の管理者権限とネット接続が必要。

## 実行後

新しい端末でリポジトリルートから以下を実行する。

```bash
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_ROUTER_CHECK_ATTEMPTS=-1
export ZENOH_CONFIG_OVERRIDE='mode="peer";connect/endpoints=[];listen/endpoints=["tcp/127.0.0.1:0"];scouting/multicast/enabled=true;scouting/multicast/interface="127.0.0.1"'
source build/pi-ros/install/setup.bash
ros2 interface show balancing_interfaces/srv/Operate
```

上記3変数は単体ROSノード・CLIのための設定。監視・手動Launchは同じ変数を内部設定するため手動export不要。既存のROS daemonが別RMWで動作中なら、その端末のCLIを使う前にros2 daemon stopで停止する。peer通信はPi内のloopbackに限定し、外部PCはWeb HTTPで接続する。

成果物はGit管理外のbuild/pi-ros/{build,install,log}。--buildを指定した場合にoverlayが生成される。Zenohを使用する環境変数はスクリプトのプロセス内に限定し、.bashrcには追記しない。ROSノード、Zenoh router、実CAN、vcan、モータ、電源を自動起動しない。CAN設定、実機動作は別承認。LiDAR・Nav2・SLAMは将来追加で、初期に必須ではない。

## 確認

```bash
bash tools/setup_pi_ros_jazzy.sh --check
```

--checkは導入済みパッケージ、ROSパッケージの所在、Python importを確認する。未導入があれば不足一覧を表示して終了する。--planと--checkではsudo、APT更新、ダウンロードを実施しない。インストール後の実通信・QoS・ROS bag記録・CAN実機試験は別途実施する。[検証記録](../verification/pi-setup-host.md)。
