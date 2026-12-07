# Pi 監視・記録の部分起動

対象：BOARD-PI-001（PI-07）、Issue #110。[monitor.launch.py](../../raspberry_pi/src/balancing_bringup/launch/monitor.launch.py) は受信専用CANノードとWeb状態監視・記録を一括起動する。既存のZenoh routerを利用し、実CAN・操作・速度指令を起動しない。

## 起動構成

<pre class="mermaid">
flowchart LR
    R["既存Zenoh router"] --- C["balancing_can_receive / 受信専用"]
    R --- W["balancing_web / 監視・記録"]
    F["from_can_bus / 別途入力"] --> C
    C -->|"状態・観測"| W
    W --> B["ブラウザ / loopback HTTP"]
    W -->|"記録受付時のみ"| M["独立rosbag2子プロセス"]
</pre>

- Launchが管理するROSノードは受信ノードとWebの2個。RMW_IMPLEMENTATION=rmw_zenoh_cppを指定する。既存Zenoh接続設定・ROS domainを継承し、新しいrouterや物理CANインターフェースは作成しない。
- 受信ノードのenable_operation_test=false、Webの操作試験フラグなしを固定する。SocketCAN sender/receiver、twist_mux、手動指令publisherは起動しない。入力がなければ未取得と表示する。
- HTTPは既存のloopback限定。記録はユーザーの明示開始のみ。ノードの終了を検知した場合はLaunch全体の停止を要求する。Ctrl-Cによる通常終了では記録の確定処理を待つため、WebのSIGTERMまでの猶予を12秒とする。

## 起動方法（開発用）

環境を読み込み、別途Zenoh routerが利用できることを確認した端末で実行する。以下は監視用部分起動であり、実機全体の起動手順ではない。

```bash
source /opt/ros/jazzy/setup.bash
source build/pi-ros/install/setup.bash
ros2 launch balancing_bringup monitor.launch.py
```

| 起動引数 | 既定値 | 内容 |
|---|---|---|
| namespace | 空（ルート名前空間） | 2ノードの名前空間 |
| web_port | 8080 | HTTPポート |
| bag_dir | ~/balancing-bags | 保存先（ホストの起動引数のみ） |

ブラウザは同じホストの http://127.0.0.1:8080/ を使用する。Ctrl-Cで終了する。routerはこのLaunchの管理外なので停止しない。

[検証記録](../verification/pi-monitor-launch-host.md)。外部端末の監視は[SSHローカル転送](pi-remote-monitor.md)を初期候補とする。Zenoh routerの一括起動・直接外部公開・実機CAN接続・全体起動は後工程。ブラウザ実行はVMのFirefox snap権限制約により保留。権限設定は変更していない。
