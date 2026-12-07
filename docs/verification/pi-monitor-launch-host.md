# Pi 監視・記録Launchのホスト検証（2026-12-07）

対象：BOARD-PI-001、Issue #110。master c73288a（#117、#121統合後）。Ubuntu 24.04 amd64 / ROS 2 Jazzy / Zenoh。試験は人工CANフレーム・隔離loopback router・一時HTTPポート・一時保存先を使用し、実CANを開かない。

| 項目 | 結果 |
|---|---|
| colcon | PASS 4/4（fc4e4fcfc94d448e） |
| Launch引数読込み | PASS |
| 実Launchで監視ノード2個、操作・CAN送信・速度指令なし | PASS |
| 人工CANフレームからHTTP状態表示 | PASS |
| 記録中のCtrl-C相当終了、MCAP・metadata生成、保存値読戻し、両ノード停止 | PASS |
| 既存ROS回帰 | PASS（Launch再試験含む8891e54e771d43c4） |
| CTest | PASS 95/95（8650f4205aea43c5） |
| 通常・UBSan全回帰 | PASS（09ed83f9552649b3） |
| 仕様整合・Doxygen | PASS（13仕様、7 TODO、147 Markdown、600 API参照、Launch・文書リンク確認） |

試験は tests/test_pi_monitor_launch.py。起動後に人工CAN報告を送り、HTTPで状態と連番を確認。HTTPで記録開始し、追加報告を送った後、LaunchへSIGINTを送り終了コード0を確認した。MCAPのPowerStatusを読戻し、記録内容とHTTPポート・受信publisherの消失を確認した。

FirefoxはVMのMCP実行環境で snap-confine が権限上の理由により起動を拒否した。ブラウザ実描画・JSは未検証。権限を変更しない。異常終了時のLaunch伝播、routerの自動起動、実機・外部公開、電断復旧は未検証。既存router利用・Web終了猶予12秒は今回の部分起動の実装判断。実機閾値・CAN契約・製品FWは変更しない。

再現：ROS 2とoverlayをsourceした後、`python3 tests/test_pi_monitor_launch.py`。[起動設計](../development/pi-monitor-launch.md)。

## 2026-12-07: DDS置換・routerなしへの変更

master decfacc（#124統合）から、ユーザー指示でrmw_zenoh_cppのpeer直接通信に変更。monitor.launch.py、manual_command.launch.pyでRMW_IMPLEMENTATION=rmw_zenoh_cpp、ZENOH_ROUTER_CHECK_ATTEMPTS=-1、peer・接続先なし・loopback待受・multicast探索を指定する。rmw_zenohdを起動しない。従来のrouter試験結果は変更前の記録として上に残す。

| 項目 | 結果 |
|---|---|
| colcon 4パッケージ | PASS（58c5e8b3eb1843d6、3527cc3b971340f4） |
| routerなし監視Launch・人工CAN報告→HTTP・rosbag2 MCAP確定/読戻し | 3回PASS（58c5e8b3eb1843d6、3527cc3b971340f4、0e157209f97f4fb6） |
| routerなし手動Launch・twist_mux→guard・不正/古い入力拒否 | 初回失敗後3回PASS（ab8bd3638fd04892、0e157209f97f4fb6） |
| CTest | PASS 96/96（b5beef085cd240c7） |
| 通常・UBSanホスト回帰 | PASS（1b310a9adf554e2e） |

手動Launch初回はgraph発見後の最初の入力がmuxに届いたがguard出力なし（3527cc3b971340f4）。再試験で合格し、試験クライアントのgraph発見後待ち時間を0.15秒から1秒に変更した上で2回連続合格。起動時の初回データ経路の確立は未保証であり、100msの鮮度閾値や実装は変更しない。原因の厳密な特定・長時間試験・Pi実機の通信は未実施。routerなしでの実vcan・操作サービスの再検証は別工程。既存の試験用routerを用いる回帰試験はそのまま保持する。ROSノード間はPi内に限定し、外部PCは従来どおりLAN HTTPで接続する。

## #125統合後のpeer直接通信回帰（2026-12-07）

master 870117e。既存のホストROS結合試験7本を製品Launchと同じrmw_zenoh_cppのpeer設定へ変更し、一括実行した。各試験の人工入力・期待値・期限条件は保持する。共通設定はtests/test_pi_ros_receive.pyのpeer_config。監視Launch・手動Launchの試験も同じヘルパーを利用する。

| 試験 | 結果 |
|---|---|
| test_pi_ros_receive.py | PASS：全8観測・状態・期限・不正フレーム |
| test_pi_ros_operation.py | PASS：全7操作・候補・応答・取消し・期限 |
| test_pi_web_monitor.py | PASS：10トピック・HTTP・鮮度 |
| test_pi_web_operation.py | PASS：HTTP→サービス→人工CAN候補→結果 |
| test_pi_ros_recording.py | PASS：選択/全公開トピックのMCAP記録・読戻し |
| test_pi_manual_mux.py | PASS：手動mux・時刻検査 |
| test_pi_monitor_launch.py | PASS：監視Launch・記録の終了確定 |

一括試験job 6b2c99e4b5804ec9、終了コード0。製品ソース・鮮度閾値・CAN契約に変更なし。vcan本試験は管理者権限を必要とするため今回は既存router方式のまま保持（#117で2回合格済み）。routerなしでのvcan本試験、実機CAN、外部PCブラウザ、長時間負荷は未検証。テスト用のrouter設定ヘルパーは既存vcan試験専用として残す。

## #126統合後：SocketCAN受信付き監視Launch（2026-12-07）

master 2f305b6。monitor.launch.pyにcan_interface（空が既定）を追加。指定時のみ既存ros2_socketcan receiverをLifecycle configure→activateし、kernel受信時刻・Classic CANを使用する。sender、操作サービス、速度指令は起動しない。既存CAN設定を変更しない。

| 項目 | 結果 |
|---|---|
| colcon 4パッケージ | PASS |
| 引数未指定の監視Launch・人工CAN→HTTP・MCAP読戻し | PASS |
| 存在しないCANインターフェース指定時の起動失敗と全ノード終了 | PASS |
| routerなしの既存ROS結合7試験 | PASS（ce983f12aa18404d、exit 0） |
| CTest | PASS 96/96（48e2d21669cc4b36） |
| 通常・UBSan全回帰 | PASS（b166178465014f62、exit 0） |
| 仕様整合・Doxygen・フォルダリンク | PASS（13仕様、7 TODO、151 Markdown、600 API参照） |
| 受信成功側のLifecycle activate・実SocketCAN→Web | 未検証 |

job 80df60bb2e324ba4（exit 0）。存在しないインターフェース名を事前確認し、実receiverのconfigure失敗を観測。Launch自身がpeer RMWを設定すること、senderなし、HTTP終了を確認した。初回（75827aa134e0457d）では複数の終了イベントでROS adapterの二重終了例外が発生したため、終了要求を1回にまとめて再試験。実CAN・vcan・駆動は起動していない。エラー時のLaunchプロセスの非0終了コードは保証していない。物理CANのlisten-only化は実施していない。
