# Pi 監視・記録の部分起動

対象：BOARD-PI-001（PI-07）、Issue #110。[monitor.launch.py](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_bringup/launch/monitor.launch.py) は受信専用CANノードとWeb状態監視・記録を一括起動する。rmw_zenoh_cppのpeer間直接通信を使用し、routerは不要。実CAN・操作・速度指令を起動しない。

## 起動構成

<pre class="mermaid">
flowchart LR
    C["balancing_can_receive / 受信専用"]
    F["from_can_bus / 別途入力"] --> C
    C -->|"Zenoh peer / 状態・観測"| W["balancing_web / 監視・記録"]
    W --> B["ブラウザ / LAN HTTP"]
    W -->|"記録受付時のみ"| M["独立rosbag2子プロセス"]
</pre>

- Launchが管理するROSノードは受信ノードとWebの2個。RMW_IMPLEMENTATION=rmw_zenoh_cppを指定する。ZENOH_ROUTER_CHECK_ATTEMPTS=-1、peerモード、接続先なし、loopbackでのTCP待受・multicast探索をLaunchで指定する。ROS domainは継承する。物理CANは作成しない。
- 受信ノードのenable_operation_test=false、Webの操作試験フラグなしを固定する。SocketCAN sender/receiver、twist_mux、手動指令publisherは起動しない。入力がなければ未取得と表示する。
- HTTPは既定でLANから接続可能。記録はユーザーの明示開始のみ。ノードの終了を検知した場合はLaunch全体の停止を要求する。Ctrl-Cによる通常終了では記録の確定処理を待つため、WebのSIGTERMまでの猶予を12秒とする。

## 起動方法（開発用）

環境を読み込んだ端末で実行する。routerの起動は不要。以下は監視用部分起動であり、実機全体の起動手順ではない。

```bash
source /opt/ros/jazzy/setup.bash
source build/pi-ros/install/setup.bash
ros2 launch balancing_bringup monitor.launch.py
```

| 起動引数 | 既定値 | 内容 |
|---|---|---|
| namespace | 空（ルート名前空間） | 2ノードの名前空間 |
| web_host | 0.0.0.0 | IPv4待受アドレス（信頼できるLAN） |
| web_port | 8080 | HTTPポート |
| bag_dir | ~/balancing-bags | 保存先（ホストの起動引数のみ） |

ブラウザは http://PiのIPアドレス:8080/ を使用する。Pi内のみなら http://127.0.0.1:8080/ も利用可能。Ctrl-Cで終了する。

[検証記録](../verification/pi-monitor-launch-host.md)。外部端末の監視は[LAN直接接続](pi-remote-monitor.md)を使用する。実機CAN接続・全体起動は後工程。ブラウザ実行はVMのFirefox snap権限制約により保留。権限設定は変更していない。
