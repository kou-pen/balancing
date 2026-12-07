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
| vcan本結合試験 | PASS（2026-12-07、全4試験群を2回確認、2回目は最終成功メッセージあり） |

カーネルvcanモジュールはmodinfoで確認済み。初回準備時のVMでは既存can0がUPでありgs_usbがロードされていた。MCPの実行環境はNoNewPrivs=1、sudo -n trueとunshare -Urn trueが失敗。権限制限を解除せず、ユーザーがVM通常端末で実行した。物理CANは開いていない。

今回の試験手順・期限・名前空間構成は検証用の実装判断。実機通信や3機器のファームウェア統合試験の代用ではない。

## ユーザー実行ログ（2026-12-07 20:28 JST）

試験ブランチ HEAD 413d353142016eebdb3fb2287cec48fbb1ebb76a をVMで確認。master 3111512 とCANノード・型定義に差分なし。

```text
PASS vcan -> kernel timestamp -> ros2_socketcan -> status and attitude
PASS service -> sender -> vcan -> matching response; accepted != ON
PASS stop cancellation / late response rejection / DLC0 ESTOP on vcan
PASS no response / stale status / no automatic CAN retransmission
```

受信・送信ともinterface=vcanbaltest、use bus time=1、Classic CAN、sender loopback=true。Zenoh session closeと各ROS子プロセスのSIGINT/SIGTERMを確認。貼付ログに最終行VCAN integration PASSとシェル終了コードは含まれていないため、4群の合格を記録し、終了コードは未確認とする。試験後の通常名前空間にvcanbaltestは存在しない。実機動作・3機器実ファームウェア結合は未検証。

## master追従後の回帰

master 3111512 を取り込んだ後、CTest 95/95、仕様整合（13仕様・7 TODO・143 Markdown・600 API参照）、Doxygen生成、差分検査に合格。Pi製品ソースはmasterと同一。

## 再実行（2026-12-07 20:33 JST）

master追従後のHEAD 46bb6863d4ecc85d4a7425d31a599d1e4643291fでユーザー実行ログを再確認。前記4試験群がすべてPASS、ZenohとROS子プロセスの終了処理後に最終成功メッセージ `VCAN integration PASS` が出力された。したがって、試験本体は全項目と終了処理を通過した。シェルの終了コードそのものは貼付ログに含まれない。実CAN・実機は未検証のまま。

## #127・#128統合後のpeer方式再検証準備（2026-12-07）

master e25aa4f。従来のvcan本試験をrouterなしのpeer方式へ変更し、監視Launchの実受信経路を同じ隔離試験に追加する。製品ソース・CAN契約・鮮度閾値は変更しない。旧試験の合格記録は旧router構成の結果として保持する。

| 項目 | 結果 |
|---|---|
| Python構文・bash構文・隔離条件単体4/4 | PASS |
| colcon 4パッケージ、通常監視Launch・受信・操作サービス回帰 | PASS（5d8b20cf5cbd40dc、exit 0） |
| routerなしの隔離vcan送受信・監視Launch自動activate・MCAP読戻し | PASS（ユーザー実行ログ 22:41 JST） |

試験入口は従来と同じ tools/run_pi_vcan_test.sh。名前空間のloのみmulticastを有効にし、既存NICには触れない。graph発見後の試験待ち時間を1秒とする。実機・物理CAN・実際のブラウザは未検証。

## peer方式の実行結果（2026-12-07 22:41 JST）

試験HEAD b3d6271b5b2f0186b4cae43ada966d6cadf1cefaをVMで確認。ユーザー端末のログでは従来4試験群、receiverのみの探索、自動activate後のvcan→HTTP、MCAP確定・読戻しとノード停止の全項目がPASS、最終 VCAN integration PASS も確認。

終了時にSIGINTからの応答がなく、受信2ノードは5秒後、Webは12秒後にSIGTERMへ切り替わった。その後すべて正常終了と記録され、MCAP読戻し・HTTP停止のassertも通過した。SIGINTだけで停止することは未確認。シェル終了コードは貼付ログに含まれない。実CAN・実機は未検証。

## 自動実行の準備（2026-12-07）

#129の合格済み試験を基準に、固定のsystemd path/oneshot serviceと通常ユーザーの要求スクリプトを別PRで追加。MCP側はNoNewPrivs=1、sudo/unshareを拒否されることを再確認した。MCPの権限設定は変更せず、VM通常端末からの一度の管理者登録を前提とする。

| 項目 | 結果 |
|---|---|
| bash構文、systemd-analyze verify | PASS |
| 通常ユーザーの要求・重複拒否・最終成功判定・失敗返却 | PASS 2/2（人工service結果、3ケース） |
| 実systemd登録 | PASS（path active/enabled、設定ファイル一致、status idle） |
| 通常端末からの自動本試験 | PASS（22:54 JST、systemd Result=success、ExecMainStatus=0、status pass） |
| MCPからの自動本試験 | PASS（2026-12-08 00:04 JST、job d4c95c3591be46f2、exit 0） |

製品ソース変更なし。rootの固定コマンドはモジュール・隔離netns準備のみで、リポジトリのスクリプトは通常ユーザーで実行する。実機・物理CANは使用しない。[自動実行手順](../development/pi-vcan-test.md)。

#129はmaster d9de7b9へ統合済み。VM上で登録済みのユニットを確認した。要求スクリプトのMCP起動はINVALID_ARGUMENTで終了し、要求ファイル未作成・status idle・service inactiveのままである。許可リストを持つMCP側の起動方法は別途確認が必要であり、迂回しない。当時は通常端末での要求実行も未確認だった。後述の再試験で合格した。

## systemdによる自動本試験（2026-12-07 22:54 JST）

ユーザーが通常端末で bash tools/request_pi_vcan_test.sh を実行。試験HEAD 67764c8f1fd3e0853268bf82ed5215a351c8988c。VM保存ログと貼付ログで全7試験群と最終 VCAN integration PASS を確認。systemctl show の Result=success、ExecMainStatus=0、ActiveState=inactive、要求監視path active、status pass、要求ファイル消費済みを確認。通常名前空間のインターフェースはloとens33のみで、vcanbaltestは残っていない。

今回はLaunchの全3ノードがSIGINTで正常終了し、SIGTERMへの切替えはなかった。これは今回の観測結果であり、すべての起動条件での終了保証ではない。この時点ではMCPからの要求実行は未検証だった。実機・物理CANは未使用。

## MCPからの自動本試験（2026-12-08 00:04 JST）

ユーザーが専用コマンド balancing-vcan-test の登録とWorkerの許可リストへの追加・再起動を実施。MCP ping成功、start_jobで専用コマンドを引数なしで起動。試験HEAD 6d1c9a78076ef4117bb32bff62d70801fb343cf4、job d4c95c3591be46f2。全7試験群と最終 VCAN integration PASS、MCP終了コード0、systemd Result=success/ExecMainStatus=0、status pass、要求ファイル消費済みを確認。全3ノードはSIGINTで正常終了し、通常名前空間にvcanbaltestは残らなかった。終了時にZenoh session close後のpublish警告が2件あったが、試験の合否・MCAP読戻しには影響しなかった。実機・物理CANは未使用。VM固有の専用コマンド登録とWorker設定はリポジトリ外の設定であり、新規VMでの再現には別途設定が必要。

## #130統合後の回帰（2026-12-08）

master dc65fa90bdfc37221b31dabba8f3a41216950799。MCPの専用コマンドで再実行（job 382728139c97483e、終了コード0）。全7試験群・最終VCAN integration PASS、systemd Result=success/ExecMainStatus=0、全3ノード正常終了を確認。今回SIGTERMへの切替え・Zenoh session close後のpublish警告は観測されなかった。実機・物理CANは対象外。今回のPRは回帰手順と現状説明の文書更新のみであり、製品コード・閾値は変更しない。

## #131統合後のWeb鮮度回帰（2026-12-08）

master 1972e9ef2dc9cd53c2dae0ad1ae020103e8b77c7を基準に、tests/test_pi_monitor_launch.pyの隔離vcan分岐へ状態報告途絶と復帰を追加（試験コミット b42c30d62a211510a0f67d7a909bbc58232fabbd と同一の試験内容）。最後の正常値がHTTP上でstaleとなりvaluesが空になること、新しいsequence=43の状態フレームのみでfreshに復帰すること、後続のsequence>=44をMCAPから読戻せることを確認した。MCP job 561077904a1c4a29、全8試験群・最終VCAN integration PASS、終了コード0、監視3ノード正常終了。Python構文・git差分検査PASS。製品コードは変更なし。colcon直接実行はROS underlay未読込みによりament_package importで失敗し、既存の同一製品ソースのビルド成果物を使って試験した。当時は現ブランチでの再ビルドが未完了だった。2026-12-08、専用コマンド balancing-pi-build による再ビルドは4パッケージPASS（job 054686bf43cd4312、終了0）。同じ試験HEAD 88befc5で隔離vcan全8群・最終PASS、全3ノード正常終了（job 7511efb401f74c5c、終了0）。物理CAN・実機・外部ブラウザは未検証。
