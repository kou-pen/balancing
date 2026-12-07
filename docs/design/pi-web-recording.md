# Pi Web rosbag2記録管理

対象：BOARD-PI-001（PI-06）、Issue #110。状態モニター（#119統合済み）に記録機能のみを追加する。機体の実操作・速度指令は未接続。人工フレーム試験用の操作受付は[別設計](pi-web-operation.md)。

## 構成

<pre class="mermaid">
flowchart LR
    G["ROS graph"] --> N["MonitorNode / 0.5秒ごとの一覧"]
    N --> R["Recorder / 専用監視スレッド"]
    W["ブラウザ / 記録選択"] <-->|"HTTP"| H["Flask"]
    H <-->|"受付と状態"| R
    R -->|"固定argv / 子プロセス"| B["ros2 bag record"]
    T["ROS公開トピック"] --> B
    B --> M["MCAP / metadata.yaml"]
</pre>

| ファイル | 責務 |
|---|---|
| [recorder.py](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/recorder.py) | 動的一覧、記録受付、子プロセス監視、容量不足・終了処理 |
| [monitor.py](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/monitor.py) | ROS graph取得、HTTP API、終了時の記録停止 |
| [index.html](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/templates/index.html) / [monitor.js](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/static/monitor.js) | トピック選択、開始・停止、保存先・記録状態表示 |

ROS graphから発行元のある、単一型・非hiddenのトピックを一覧化する。選択記録は開始時に選択したトピックだけ、全記録はrosbag2の --all-topics（同一ROS domainの公開トピック、後から発見したものも対象）を使用する。サービスイベント・hiddenトピックを明示的に全記録する機能は対象外。一覧の更新が2秒以上途絶した場合は開始不可。ROS executorは記録側のロック待ちをせず、競合時にはその周期の一覧更新を飛ばす。

## HTTP APIと保存先

| API | 内容 |
|---|---|
| GET /api/recording | 状態・保存先・記録モード・一覧・ローカルPOST用token |
| POST /api/recording/start | mode=selected/all、topicsの配列。受付202は記録成立ではない |
| POST /api/recording/stop | 停止受付。終了確定を待たず202を返す |

同一Origin検査（Originヘッダーがある場合）・プロセスごとのtokenを維持する。通常監視はLAN接続可能で、利用者認証は行わない。信頼できるLANで使用する。記録先は起動引数 --bag-dir（既定 ~/balancing-bags）、ブラウザからは変更不可。記録ごとに日時とランダム識別子を持つディレクトリ名を割り当てる。任意コマンド・shell・削除APIを持たない。ログは同じ親ディレクトリの .log。容量確保のため既存記録を削除しない。

## 記録状態と異常

| 状態 | 意味 |
|---|---|
| idle | 未開始またはプロセス起動前の取消し |
| starting | 開始受付済み |
| running | 子プロセス稼働中（メッセージ記録数は未確認） |
| stopping | 停止・ファイル確定待ち |
| finished | 正常終了コードとmetadata.yamlの存在を確認 |
| error | 起動失敗、容量不足、予期しない終了、終了タイムアウト等 |

専用監視スレッドが最大約100ms間隔で確認する。開始前と稼働中に空き容量を調べ、256MiB未満では開始拒否または停止処理・errorとする。容量判定は試験用初期値であり、急なディスク満杯やOS I/O遅延を完全には防げない。記録プロセスのキャッシュは16MiB指定。停止はSIGINT、5秒超でSIGTERM、8秒超でSIGKILL（異常終了扱い）。ブラウザ切断だけで記録停止しない。モニター正常終了時は子プロセスの停止を行う。強制終了・電断時の回復、複数モニター間の排他、負荷・長時間記録は未検証。finishedは全データの欠落なしを意味しない。

機体制御ノードとは別プロセスであり、記録からCAN送信・ARM・速度指令を発行しない。実際のPi上でのCPU・ストレージ競合評価は後工程。

[検証記録](../verification/pi-web-recording-host.md)。
