# Pi 監視・記録の部分起動

対象：BOARD-PI-001（PI-07）、Issue #110。[monitor.launch.py](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_bringup/launch/monitor.launch.py) は受信専用CANノードとWeb状態監視・記録を一括起動する。rmw_zenoh_cppのpeer間直接通信を使用し、routerは不要。CANインターフェースを明示した場合はSocketCAN受信を追加する。送信・操作・速度指令は起動しない。

## 起動構成

<pre class="mermaid">
flowchart LR
    C["balancing_can_receive / 受信専用"]
    V["既存CANインターフェース / 指定時のみ"] --> R["ros2_socketcan receiver"]
    R -->|"from_can_bus / kernel stamp"| C
    C -->|"Zenoh peer / 状態・観測"| W["balancing_web / 監視・記録"]
    W --> B["ブラウザ / LAN HTTP"]
    W -->|"記録受付時のみ"| M["独立rosbag2子プロセス"]
</pre>

- Launchが管理するROSノードはCAN変換ノードとWebの2個、およびcan_interface指定時のSocketCAN受信ノード。RMW_IMPLEMENTATION=rmw_zenoh_cppを指定する。ZENOH_ROUTER_CHECK_ATTEMPTS=-1、peerモード、接続先なし、loopbackでのTCP待受・multicast探索をLaunchで指定する。ROS domainは継承する。物理CANは作成しない。
- 受信ノードのenable_operation_test=false、Webの操作試験フラグなしを固定する。SocketCAN sender、twist_mux、手動指令publisherは起動しない。can_interfaceを明示するとreceiverをconfigure→activateし、Classic CANとuse_bus_time=trueを使用する。指定なしではreceiverも起動しない。入力がなければ未取得と表示する。受信開始失敗時はLaunch全体を終了し、自動再試行しない。
- HTTPは既定でLANから接続可能。記録はユーザーの明示開始のみ。ノードの終了を検知した場合はLaunch全体の停止を要求する。Ctrl-Cによる通常終了では記録の確定処理を待つため、WebのSIGTERMまでの猶予を12秒とする。

## 隔離送受信モード

`isolated_operation_test:=true` の場合のみ、非特権・loとvcanbaltestのみの名前空間・loopback HTTPを検査して、受信と操作/速度senderを一括起動する。3端点のACTIVE成立後に試験Webを開始する。通常起動は従来の受信監視のみ。操作・速度の実機用設定、物理CAN送信、LAN操作認証は未実装。試験の実行方法は[隔離vcan](pi-vcan-test.md)、証拠は[一括起動検証](../verification/pi-runtime-launch-host.md)。

## 起動方法（開発用）

環境を読み込んだ端末で実行する。routerの起動は不要。以下は監視用部分起動であり、実機全体の起動手順ではない。

```bash
source /opt/ros/jazzy/setup.bash
source build/pi-ros/install/setup.bash
ros2 launch balancing_bringup monitor.launch.py
```

| 起動引数 | 既定値 | 内容 |
|---|---|---|
| can_interface | 空 | 既存CANインターフェース（受信のみ）。未指定はSocketCANなし |
| namespace | 空（ルート名前空間） | ノードの共通名前空間 |
| web_host | 0.0.0.0 | IPv4待受アドレス（信頼できるLAN） |
| web_port | 8080 | HTTPポート |
| bag_dir | ~/balancing-bags | 保存先（ホストの起動引数のみ） |

ブラウザは http://PiのIPアドレス:8080/ を使用する。Pi内のみなら http://127.0.0.1:8080/ も利用可能。Ctrl-Cで終了する。

[検証記録](../verification/pi-monitor-launch-host.md)。外部端末の監視は[LAN直接接続](pi-remote-monitor.md)を使用する。基板監視時は対象のCANインターフェースを事前確認し、既存の起動コマンドにcan_interface引数を明示する。Launchはインターフェースの作成、UP、ビットレート設定を行わない。受信成功側の実SocketCAN結合と実機全体起動は未検証。物理バスのACK等のリンク層動作を停止するlisten-only設定ではない。ブラウザ実行はVMのFirefox snap権限制約により保留。権限設定は変更していない。

## 停止専用の実機操作経路（レビュー前）

通常起動は受信専用のまま。明示的な `physical_stop_only` とCANインターフェース指定が揃う場合だけ、既存 `robot/operate` をPOWER_OFF、DISARM、EMERGENCY_STOPに限定して使用する。実CANの使用は別途承認する。人工試験・単軸監視・速度入力との混用を拒否する。Webは引き続き受信専用。

既存コーデックと要求番号・応答照合を共用する。停止だけを非ブロッキングSocketCANへ引き渡し、任意CANフレームのROSトピックを実送信に接続しない。kernel受付を物理停止とは扱わず、自動再発行しない。応答なしのESTOPは非追跡。受信は従来のros2_socketcanが所有する。

colconで変更した2パッケージのビルド、既存ROS操作回帰・vcanガード4件、存在しないIF/試験モードとの混用拒否を確認。新規停止専用vcan試験と既存の全隔離vcan結合試験はPASS（2026-12-12、対象52e3f5f、colcon 4/4 job b65202dcebda428b、隔離vcan job 6bced58166bd49e4、終了0）。専用runnerの作業ツリーに既存の未コミットmotor_bench.js変更を保持して実行した（停止経路のC++/Launch/試験は対象コミットと同一）。停止応答の入力は人工ROSフレーム。実機への送信なし。通常運転用のPOWER_ON/ARM/速度は未接続。
