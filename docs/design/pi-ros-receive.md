# Raspberry Pi — CAN受信専用ROS 2ノード

対象：BOARD-PI-001、PROTO-PWR-001、PROTO-REMOTE-001、Issue #110。実装は [CanReceiveNode.cpp](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_can/src/CanReceiveNode.cpp)。既存CAN CodecとPeerStateを共用し、独立した状態・観測をROS 2へ配信する。受信部分は#115統合済み。[操作受付・試験用送信候補](pi-ros-operation.md)は明示試験モード限定。実CAN送信は未実装。

## 処理

<pre class="mermaid">
flowchart LR
    RX["from_can_bus / can_msgs Frame"] --> AGE["受信時刻・期限の検査"]
    AGE --> CODEC["CanPeer / 既存Codec"]
    CODEC --> STATE["PeerState / F303・F446状態"]
    CODEC --> SAMPLE["各物理量の型変換"]
    STATE --> STATUS["power/status・robot/status"]
    SAMPLE --> OBS["独立した8観測トピック"]
</pre>

- ノード名・実行ファイル名は balancing_can_receive。相対トピック名のため名前空間・remapが利用できる。入力はros2_socketcanのClassic CAN用from_can_bus。CAN FDは対象外。
- 状態2トピックは受信時および50 ms wall timerで発行し、未受信・通信途絶時もhas_sample/freshで識別する。状態の値は最後の有効報告を保持。観測8トピックは個々の有効フレームの受信時だけ発行する。詳細な型・物理単位は[ROS型設計](pi-ros-interfaces.md)。
- 既存Codecで固定ID、拡張フレーム、DLC、値を検査する。不正・標準・RTR・NaN等を無視し、操作応答とFAULT履歴は現段階で状態に変換しない。受信エラーフレーム・他基板ESTOPで両状態を失効し、その時刻以前のキューを無効化する。新規状態報告でのみ復帰。
- QoS初期案：入力best effort/volatile/keep last 64、状態reliable/volatile/keep last 1、物理量best effort/volatile/keep last 1。既存ros2_socketcan 1.4.0のreliable publisherとも接続可能な要求。観測欠落は補間・自動再送しない。
- シングルスレッドexecutorでPeerStateを所有する。通常起動ではCAN送信publisher・操作service・速度入力を作らない。試験モードの操作serviceと候補publisherは別経路。

## 時刻と鮮度

ros2_socketcan 1.4.0の受信ノードは use_bus_time=true を指定する前提。同一Pi上のカーネル受信時刻（SIOCGSTAMP、システム時刻）を入力header.stampで受け取る。use_bus_time=falseのROSコールバック付近の時刻ではバス滞留を正しく評価できないため、将来のLaunchでtrueに固定する。入力は同一ホストからの信頼済み受信経路に限定する。

wall clockとsteady clockを採取し、入力stampとの差をusに切上げ、steady clockの受信相当時刻に換算する。起動前・失効境界以前・未来・期限切れ・各型内の逆順/同時刻を拒否する。時刻の大きな不連続（前回採取からのwall/steady経過差20 ms超、またはwall逆行）を検出した場合は状態を失効。小さな時計補正、未通知欠落、リプレイや任意の発行元の真正性までは保証しない。時計不連続時に手動速度指令のstamp高水位をリセットし、鮮度期限1回分は新規速度候補を抑止する。単調時計で壁時計を挟む採取を最大3回行う。人工時計によるWeb表示試験は実施、実ROSノードの時計逆行注入と旧時計区間の完全な識別は未検証。通常監視・物理CAN送信許可には変更なし。一致応答の後はバス受信時刻で状態失効境界を更新し、処理待ちの後続状態を受理する。

| 起動時パラメータ | 初期値 | 内容 |
|---|---:|---|
| status_max_age_ms | 500 | F303/F446状態の鮮度 |
| observation_max_age_ms | 250 | 個別物理量の受理期限 |

監視Launchの同名引数をCANノードとWeb表示の両方へ渡す。Webは独立した配信途絶期限1秒を引き続き適用する。`response_max_age_ms` も同じLaunch引数から試験用操作クライアントへ渡す。

どちらも1〜60000 msの読取専用パラメータ。発行周期50 ms、上記期限、時計差20 msは今回の監視用実装判断で、実機保護の確定値ではない。実機制御・操作許可には未使用。下流は自らの受信期限も監視する必要がある。stampはROS発行時刻、sample_age_usはPi受信相当時刻からの経過。MCU側計測時刻や絶対単調時刻とは異なる。

## 検証

[検証記録](../verification/pi-ros-receive-host.md)のとおり、colconによるC++ノードビルドと独立loopback Zenoh上でのPython/C++ ROS通信を確認。入力はテスト用can_msgs/Frameを生成し、実SocketCAN・vcan・実機は開かない。実バスからの時刻・欠落通知やQoS性能、実送信、3機器結合は別工程。操作応答の試験は[操作検証](../verification/pi-ros-operation-host.md)。
