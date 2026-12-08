# Pi Web状態モニター

対象：BOARD-PI-001（PI-01、PI-02、PI-06）、Issue #110。Python/rclpyとFlaskによる初期UI。状態表示は#119統合済み。[rosbag2記録管理](pi-web-recording.md)を#120で統合。[試験用Web操作](pi-web-operation.md)を#121で統合。監視・記録だけの[部分起動](../development/pi-monitor-launch.md)を追加。実機操作・速度入力はまだ提供しない。

## 構成

<pre class="mermaid">
flowchart LR
    ROS["ROS状態2・観測8トピック"] --> NODE["MonitorNode / rclpy"]
    NODE --> CACHE["MonitorState / 鮮度検査"]
    CACHE --> HTTP["Flask / GET api/state"]
    HTTP --> UI["ブラウザ / 状態・観測パネル"]
</pre>

| ファイル | 責務 |
|---|---|
| [monitor.py](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/monitor.py) | ROS購読、HTTP、起動・終了 |
| [state.py](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/state.py) | 観測キャッシュ、時刻と表示期限の検査 |
| [index.html](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/templates/index.html) | 表示ページの構造 |
| [monitor.js](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/static/monitor.js) | HTTP取得・表示期限・DOM更新 |
| [monitor.css](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/static/monitor.css) | PC・スマートフォン向け表示 |

[既存ROS型](pi-ros-interfaces.md)の状態2・物理観測8トピックをそのまま購読する。F303/F446の状態、操作元、FAULT・フラグ、姿勢角と角速度、Yaw角速度、前後位置と速度、左右車輪、左右脚、速度目標を表示する。単位はROS型どおり。観測の同期・姿勢推定・Yaw角の積分を行わない。未割当ビットは生値。

## 表示鮮度

- ROS購読は状態reliable、観測best effort、どちらもvolatile/depth1。受信ノードの発行時刻stampとsample_age_usを同一ホストの時刻で検査し、受信後の経過は単調時計で加算する。起動前・未来・重複/逆順・滞留した発行を拒否する。
- 未受信またはhas_sample=falseは未取得。上流fresh=false、状態の年齢500ms以上、観測250ms以上、発行からの経過1000ms以上は期限切れ。非有限観測も無効。古い数値を正常な0や現在値として表示しない。
- 時計不連続（20ms超のwall/steady差、逆行）は鮮度のみ失効し、値をSTALEとして保持する。人工時計で検証する。別ホストの時計・小さな補正・実測遅延は未検証。
- 状態表示APIはGETのみ。記録APIは別経路。JSONのquality、age_ms、remaining_ms、valuesを返し、未取得・非有限値は空。期限切れの有限な最終値はSTALEとして保持する。HTTPスレッドにはロック下でコピーを渡す。ブラウザは約100ms間隔で取得し、応答の滞留・残り期限・通信途絶・非表示タブを考慮してSTALE表示へ切り替える。HTTP応答期限1秒、通信途絶時も最終値を保持し、操作の鮮度判定には使わない。ブラウザのタイマーが停止している間の更新は保証しない。これらの期限は監視用であり実機保護閾値ではない。

## 起動（開発用）

ROS環境とoverlayを読み込んだ上で、[peer通信の環境変数](../development/pi-ros-setup.md)を設定した端末で以下を実行する。単体起動の既定はloopback。LAN利用時は --host 0.0.0.0 を指定する。監視LaunchはLAN待受が既定。

```bash
ros2 run balancing_web monitor --port 8080
```

同じホストのブラウザで http://127.0.0.1:8080/ を開く。デフォルトポート8080、変更は--port。状態が届かなければ未取得を表示する。ROS・HTTP・実機の接続状況を混同しない。外部端末の監視・記録は[LAN直接接続](../development/pi-remote-monitor.md)を使用する（実外部端末未検証）。信頼できるLAN限定、Web利用者認証なし。機体操作のセッション管理は別工程。記録管理は別ページを参照。操作サービスクライアントは明示試験モード限定。CAN送信・速度指令publisherは実装しない。Flask開発サーバーは初期開発用途であり本番公開用ではない。

[検証記録](../verification/pi-web-monitor-host.md)。
