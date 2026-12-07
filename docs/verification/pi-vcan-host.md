# Pi SocketCAN / vcan結合試験の検証（2026-12-07）

対象：BOARD-PI-001、PROTO-PWR-001、PROTO-REMOTE-001、Issue #110。master 6ca51c8（#116統合後）。Balancing VM Ubuntu 24.04 / ROS 2 Jazzy / ros2_socketcan 1.4.0。製品ソースに変更なし。

## 実装

- tools/run_pi_vcan_test.sh：ユーザー端末から新規ネットワーク名前空間を作成し、loとvcanbaltestのみを起動。通常ユーザーへ権限を落として試験を実行。
- tests/test_pi_vcan_integration.py：インターフェースの種類・個数・UP・非rootを先に検査し、隔離内のみros2_socketcanの実ノードをLifecycle制御。実vcan送信をRAW socketで観測し、人工応答を返す。
- tests/test_pi_vcan_guard.py：隔離条件を標準Pythonのみで検査。通常ホスト試験とCTestに登録。

## 実行結果

| 試験 | 結果 |
|---|---|
| bash構文・Python構文 | PASS |
| 隔離条件単体試験 | PASS 4/4 |
| 現在のVM名前空間で直接実行 | PASS（起動前拒否、can0未使用） |
| CTest | PASS 93/93（228ba6d35f944920） |
| 通常・UBSan全回帰 | PASS（892abbcf05274f8c） |
| 既存ROS受信・操作試験 | PASS（825bdb7ebae346c2） |
| 仕様整合・Doxygen | PASS（13仕様、7 TODO、137 Markdown、599 API参照、文書リンク確認） |
| vcan本結合試験 | NOT_RUN（管理者操作待ち） |

カーネルvcanモジュールはmodinfoで確認済み。VMの既存can0はUPでありgs_usbがロードされている。MCPの実行環境はNoNewPrivs=1、sudo -n trueとunshare -Urn trueが失敗。権限制限を解除せず、VM通常端末で[実行手順](../development/pi-vcan-test.md)を実行して結果を確認する。物理CANは開いていない。vcan本試験合格まではレビュー可能状態にしない。

今回の試験手順・期限・名前空間構成は検証用の実装判断。実機通信や3機器のファームウェア統合試験の代用ではない。
