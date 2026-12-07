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
