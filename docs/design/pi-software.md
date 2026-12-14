# Raspberry Pi ソフトウェア設計ガイド

Pi は基板から届いた状態を表示・記録し、明示的に許可した範囲で操作要求を仲介します。**Pi が要求を送ったこと、基板が受理したこと、実際に状態が変わったことは別です。** 例えば電源 ON を確認するには、操作の応答ではなく、新しい電源状態報告を見ます。

| 目的 | 参照先 |
|---|---|
| 構成の決定理由・通信契約 | [BOARD-PI-001](../specs/boards/pi.md)、[電源 CAN](../specs/protocols/power_can2.md)、[操作 CAN](../specs/protocols/remote_can2.md) |
| 環境構築・通常監視 | [ROS 2 の準備](../development/pi-ros-setup.md)、[監視起動](../development/pi-monitor-launch.md)、[LAN 監視](../development/pi-remote-monitor.md) |

## 1. どのパッケージを読むか

`raspberry_pi/src/` 以下の 4 パッケージが対象です。監視 Launch は `rmw_zenoh_cpp` の peer 間通信を使い、別途 Zenoh router を起動しません。ブラウザは ROS に直接参加せず、Web サーバーへ HTTP で接続します。

| パッケージ | 責務と入口 |
|---|---|
| `balancing_bringup` | 起動構成、引数の組み合わせ、SocketCAN 端点のライフサイクル。まず `launch/monitor.launch.py` を読む |
| `balancing_interfaces` | [ROS 型](pi-ros-interfaces.md)。状態・観測は `msg/`、単発操作は `srv/Operate.srv`、終端通知は `msg/OperationResult.msg` |
| `balancing_can` | C++ の `CanReceiveNode.cpp` が ROS と CAN を接続。`PeerState.cpp` は鮮度・応答照合、`OperationGate.cpp` は操作の事前判定 |
| `balancing_web` | Python の `monitor.py` が画面と API、`state.py` が表示用状態、`recorder.py` が記録を担当 |

## 2. 監視と操作の境界

`monitor.launch.py` の用途を 6 通りに整理します。独立した 6 個のフラグではありません。中央の 4 モードは相互排他で、単軸監視とも併用できません。

| 用途 | 選択条件 | できること・できないこと |
|---|---|---|
| 通常監視 | 既定 | 状態表示・記録。CAN 送信なし。`can_interface` 未指定なら SocketCAN 受信端点も起動しない |
| 隔離試験 | `isolated_operation_test` | 非特権の隔離環境で `vcanbaltest` を使用。受信・操作送信・速度送信の 3 端点が ACTIVE になってから試験 Web を起動 |
| 停止専用 | `physical_stop_only` | 停止系に限定。通常の操作権限は与えない |
| 機体操作 | `physical_operation` | 機体への明示操作。速度経路は別に `physical_motion_verified` を要求 |
| 電源単体 | `physical_power_bench` | 駆動系を物理的に切り離した F303 単体が前提。機体操作とは区別する |
| 単軸監視 | `bench_motor` などの観測条件 | [モーター診断](../development/motor-bench-monitor.md)。非常停止経路は別指定。駆動指令を出す画面ではない |

別の起動ファイルもあります。`six_axis_monitor.launch.py` は 2 バス・6 軸の診断用で、任意の非常停止経路を通常操作と分けます。`manual_command.launch.py` は [手動入力の選択](pi-manual-mux.md) 用です。速度候補は `MotionCandidate.cpp` が扱い、次の単発操作とは別経路です。

## 3. CAN 受信から結果判定まで

[受信経路](pi-ros-receive.md) は SocketCAN → `from_can_bus` → CAN ノード → 状態・観測トピック → Web です。最後の値が残っていても、`fresh=false` なら現在値として扱いません。

| 順番 | 見る場所 | 判定 |
|---|---|---|
| 1. Pi での受付 | `robot/operate` の `submission` | `REJECTED` はローカル拒否。`SUBMITTED` は応答待ち。`SUBMITTED_UNTRACKED` は非常停止など応答を追跡しない引き渡し |
| 2. 応答の照合 | `robot/operation_result` | 操作番号と `request_id` を組にして確認。`correlation_id` は ROS 内の識別子で CAN 番号ではない |
| 3. 基板の判断 | `completion` と `wire_result` | `MATCHED` のときだけ `wire_result` を読む。拒否応答も照合は成立する。`TIMEOUT`、`CANCELLED`、`TRANSPORT_ERROR` から受理を推測しない |
| 4. 状態の確認 | `PowerStatus` / `RobotStatus` | 応答で状態を上書きしない。対象基板から届いた新鮮な報告で目的の状態を確認する |

## 4. Web 画面と記録

- **監視・記録**：[状態表示](pi-web-monitor.md)と[記録管理](pi-web-recording.md)は機体操作とは独立しています。記録開始時に選択したトピックを別プロセスの rosbag2 で MCAP に保存します。画面を開くだけでは記録されません。
- **操作**：物理モードを選んでも Web 操作は既定で無効です。`physical_web_operation` はループバック限定で、対象に応じて `stop`、`power`、`robot` に制限します。診断用の `bench_estop` は非常停止専用です。LAN で監視できることは操作権限を意味しません。
- **速度入力**：[入力試験](pi-web-input-test.md)と物理 Web 速度入力は別です。後者は機体用 Web 操作・速度経路に加え、`physical_web_motion` と速度・旋回・入力鮮度の制限を検査します。

## 5. どこまで確認できているか

[隔離試験の記録](../verification/pi-runtime-launch-host.md)には、当時の版で 3 端点の起動・終了、操作、速度指令、MCAP 終了を確認した結果があります。[再検証手順](../development/pi-vcan-test.md)と[検証記録一覧](../verification/index.md)で対象版を確認してください。隔離 vcan の合格は、この版のブラウザ操作、物理 CAN、実機の電源遷移や停止の確認にはなりません。

[Pi 仕様](../specs/boards/pi.md)の進捗欄や[操作の初期設計](pi-ros-operation.md)には、送信経路が未実装だった時点の記述があります。通信契約は仕様を、現行の起動条件は上記 Launch と各ノードを、実測の有無は対象版の検証記録を参照してください。
