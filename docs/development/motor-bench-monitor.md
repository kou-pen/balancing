# Pi 単軸モータ監視（受信専用）

2026-12-10、Issue #27 / #110。機体完成前の無負荷単体試験で、C620/M3508またはRS06の1軸を監視する。回転指令・停止指令・設定変更の機能はない。既存の試運転FWとは独立している。

## 起動

[Pi環境](pi-ros-setup.md)のROS 2 Jazzyとoverlayを準備し、既に安全に構成された受信インターフェースを用いる。下記は観測設定の例であり、通電・モータ回転を指示する手順ではない。CANインターフェース名と軸IDは実機で確認した値に置き換える。

~~~bash
# C620のID1を受信監視する例
ros2 launch balancing_bringup monitor.launch.py can_interface:=can0 bench_motor:=c620 bench_motor_id:=1
~~~

~~~bash
# RS06の人工ID例。実機で確認したmotor/host IDに置換すること。
ros2 launch balancing_bringup monitor.launch.py can_interface:=can0 bench_motor:=rs06 bench_motor_id:=1 bench_host_id:=0x5a
~~~

PiのIPアドレスを使い、ブラウザで http://PiのIPアドレス:8080/motor-bench を開く（同一の信頼できる開発用LANのみ）。通常画面のリンクからも開ける。別PCへの公開が不要なら web_host:=127.0.0.1 とする。観測軸を変える場合はLaunchを終了し、引数を変更して再起動する。実機FWのID設定を変更する機能ではない。

| 引数 | 意味 |
|---|---|
| bench_motor | off（既定・通常監視）/ c620 / rs06 |
| bench_motor_id | 選択モータのID。C620は1〜4、RS06は1〜255 |
| bench_host_id | RS06の実ホストID。モータIDとは異なる値 |
| bench_speed_range | RS06のFWで確認できた場合のみ15または50（rad/sの絶対値） |
| bench_report_type | RS06は空欄でType2/24、2または24で報告種別を選択 |
| observation_max_age_ms | 表示鮮度期限（既定250 ms）。実機の保護閾値ではない |

## データ経路と表示

SocketCANのカーネルフィルタ → ros2_socketcanの受信ノード → from_can_bus → Web受信キャッシュ → GET /api/motor-bench → 表示画面。モータ監視モードでは通常の機体状態フィルタに代えて選択軸だけを通す。CANエラーは受信する。通常監視（bench_motor=off）の受信条件は変更しない。送信を含むisolated_operation_testとモータ監視は同時に有効化できない。Webにモータ操作POSTルートはない。既存の記録機能ではfrom_can_busを選択できる。

- C620はロータ角・角速度・温度・電流生値。実電流換算や出力軸換算は行わない。
- RS06は角度・トルク（現行仕様に基づく暫定換算）、温度、モード、故障ビット、Type2/24。速度範囲未指定時は生値のみ。
- 受信間隔はROSへ到達した対象フレーム間のカーネルstamp差。受信数はROS受理分、Type2/24混在の間隔は各報告周期を意味しない。
- 未取得、期限切れ、時刻異常、CANエラーの際に表示値をクリアする。HTTP応答遅延・途絶、非表示タブでも古い表示を現在値にしない。
- 直近10秒の表示履歴は約100ms間隔のHTTPサンプルであり、全受信フレームの波形ではない。完全な記録はrosbag2等で取得し、必要に応じ [CANログ解析](preassembly-bench.md) を使用する。

ファイル構成：motor_feedback.py（選択・受信デコード、CSVツールとも共用）、bench_monitor.py（表示キャッシュ）、monitor.py（ROS購読・HTTP）、templates/motor_bench.html、static/motor_bench.js、monitor.launch.py（起動時フィルタ選択）。

## 検証記録

2026-12-10、基準 master ea84a6c。人工ログ7/7、単軸キャッシュ5/5、CTest109/109（11c8824b12934617）、colcon全4パッケージ（b4322d1042d2461c）、隔離vcan（e64353270caf4bf0、終了0、VCAN integration PASS）合格。隔離試験はC620/RS06の選択軸のみカーネルフィルタ通過、HTTP値、期限切れ、HTML/JS配信、POST拒否、送信候補なしを確認。既存の通常監視・操作試験・三機器SILも回帰合格。

実ブラウザでのJS実行・実CAN・モータ回転・書込みは未検証。表示は実際の停止、電流制限、通信の完全性、安全性を保証しない。F446/F303製品FW・安全上限・CAN ID割当は変更しない。ARMビルド、全ホストスクリプトは今回再実施しない。
