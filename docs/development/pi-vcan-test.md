# Pi SocketCAN / vcan 結合試験

対象：BOARD-PI-001、PROTO-PWR-001、PROTO-REMOTE-001、Issue #110。既存ROS受信・操作受付とros2_socketcan 1.4.0の仮想バス境界を検証する。CMake、C++コンパイラを用いてホスト専用3機器SILも現行ソースからビルドする。 #129で統合した追加試験はrouterなしの標準peer設定と、受信専用監視Launchの結合を対象とする。

## 実行手順

Balancing VM（Ubuntu 24.04 / ROS 2 Jazzy）の通常ユーザー端末で、Piパッケージをビルド済みの状態から実行する。

```bash
cd ~/chatgpt-workspace/balancing-bench-operation
bash tools/run_pi_vcan_test.sh
```

sudoパスワードは必要に応じ端末で入力する。スクリプト全体をsudoで実行しない。管理者操作はvcanカーネルモジュールの読込みと、新規ネットワーク名前空間内のlo・vcanbaltestの作成/UP、およびそのloのmulticast有効化に限定。既存のcan0・NICは変更も移動もしない。unshareに失敗したら後続処理を実行しない。試験プロセスは元の通常ユーザーで起動し、終了後に名前空間を破棄する。vcanモジュールは残ることがある。

試験本体はipのJSON情報で、インターフェースがUPのloとカーネルvcan型のvcanbaltestの2個のみであることを確認する。root実行、物理CAN、追加NIC、未起動vcan、任意のインターフェース指定を拒否する。通常のVM名前空間でPython本体を直接実行しない。

## 自動実行（専用worktree方式、移行済み）

旧方式（#130）は開発用 `balancing-bench-operation` を固定試験対象としていた。開発中の未コミット変更と衝突するため、専用のdetached worktree `balancing-vcan-runner` に分離する。既存のMCP許可済みコマンド名は維持する。

初回移行は、移行PRの確定コミットから専用worktreeを作成し、VMの通常端末で一度だけ実施する。既に専用worktreeが作成済みなら作成操作は不要。

```bash
cd ~/chatgpt-workspace/balancing-vcan-runner
bash tools/install_pi_vcan_runner.sh
```

管理者パスワードが求められる場合は端末で入力する。旧runnerが要求中・実行中なら移行しない。旧開発checkoutを切り替えたり未コミット変更を上書きしたりしない。systemdの固定ユニットと制御スクリプトをroot所有で登録し、コマンド名 `/usr/local/bin/balancing-vcan-test` を維持する。MCP許可リスト・sudoersは変更しない。

以降は開発対象のclean worktreeで、次の操作を行う（MCPからはそれぞれPython実行と引数なし専用コマンドのstart_job）。

```bash
python3 tools/stage_pi_vcan_target.py
balancing-vcan-test
```

stageは同一リポジトリの確定HEADを専用detached worktreeに配置する。両worktreeの未コミット変更、別リポジトリ、要求中・実行中、ロック競合を拒否する。強制切替や削除はしない。試験前後のSHAとclean状態を照合し、別コミットのPASSを採用しない。対象checkoutの更新と試験要求は同じflockを使用する。直接Git操作で専用checkoutを試験中に変更しない。

systemd pathが空の要求ファイルの存在を検出し、固定のoneshot serviceを起動する。管理者処理はvcanモジュール読込みと新規netns内のlo/vcanbaltest作成だけ。ROS環境読込み、コミット別colcon overlayのビルド、Python試験はすべてdev-adminに権限を落として同じ隔離名前空間内で実行する。ビルド前にも隔離条件を検査する。インターネットからの依存導入はしない。任意コマンドやCAN名を要求に渡せない。物理CAN・NICの設定は変更しない。

専用worktreeの `build/pi-vcan-runner/` に `status`、`target.sha`、`latest.log` およびSHA別のROS生成物を保存する。サービス成功、対象SHA一致、clean状態、最終VCAN integration PASSの全条件が揃った場合のみ要求コマンドが終了0を返す。サービスの上限は600秒、要求側660秒。次の要求で最新ログを置き換える。明示要求のみで動作し、定期実行は行わない。

管理者側の失敗調査はVM通常端末で `systemctl status balancing-vcan-test.path balancing-vcan-test.service` と `journalctl -u balancing-vcan-test.service -n 50` を用いる。自動実行を無効にする場合は `sudo systemctl disable --now balancing-vcan-test.path`。手動試験は引き続き使用できる。

旧固定runnerは2026-12-07/08に本試験合格済み（[検証記録](../verification/pi-vcan-host.md)）。新方式は通常ユーザーによる要求・結果・stagingの回帰6/6（64d7a70bdfe54648）、隔離guard4/4（cd26ccfd70574a92）、Python構文検査、全CMake Debugビルド（job 230217e749414762）・全CTest 136/136（e21195fd106441f9）、仕様整合・差分検査合格。2026-12-13に管理者が移行登録を実施。対象コミット `5a1a65ec48a7dd6d1bb5f77a8552237ba151f519` のMCP staging成功（7893dfecdf1c4c25）、runner job `694a9941a09b400b` でROS 4/4パッケージのビルド、全隔離結合試験、F303単体・停止専用・物理操作経路の仮想CAN試験に合格。最終 `VCAN integration PASS`、終了コード0、status=pass、SHA一致を確認（fa5d2db828b44762 / b02879b0426b4fb2）。物理CAN・実機・通電なし。

## 接続

<pre class="mermaid">
flowchart LR
    C["Python試験クライアント"] -->|"robot/operate"| P["Piノード（試験モード）"]
    P -->|"operation_frame_candidate"| S["ros2_socketcan sender"]
    S --> V["vcanbaltest"]
    V --> R["ros2_socketcan receiver"]
    R -->|"from_can_bus / bus time"| P
    V <-->|"人工応答・送信観測"| E["Python RAW CAN socket"]
    P -->|"状態・観測・応答結果"| C
</pre>

すべて新規の名前空間内で実行。Zenohは製品と同じrmw_zenoh_cppのrouterなしpeer設定、loopback multicast探索、ROS domain 177、プロセス固有の名前空間。ros2_socketcanはLifecycleサービスでconfigure/activate。receiverはuse_bus_time=true、senderは仮想バス観測用loopback=true、Classic CANのみ。製品Launchのreceiverではv1の他基板からの状態・応答・停止通知を完全一致拡張IDフィルタで受信し、CAN error maskを指定する。標準C620フレーム1500fps相当の混載と人工Bus-Off、未完了HTTP接続の終了を追加試験する。候補のremapはこの試験内だけ。通常起動は受信専用のまま。F303/F446の代わりに人工フレームを送信するため、実ファームウェア3機器のSILではない。

## 監視Launchの結合試験（#129統合済み）

従来の操作受付の仮想バス試験が終了した後、同じ隔離環境で監視Launchを起動する。Lifecycleが自動でACTIVEになることをサービスで読み取り、人工の状態フレームが実vcanからWebへ到達すること、MCAPを記録・読戻しできること、終了時に受信ノードとHTTPが停止することを確認する。sender・操作サービス・速度指令の起動がないことも確認する。人工フレームのROS直接発行はこの経路では使用しない。別のコマンドは不要。

## Web操作・速度の全経路試験

同じ隔離vcan内で monitor.launch.py の isolated_operation_test:=true を使用する。通常のネットワーク、root、物理CAN、ループバック以外のHTTPは起動前に拒否する。受信・Web・mux・guard・操作/速度senderをLaunchで一括管理する。全3 SocketCAN端点のACTIVE成立後に試験Webを開始する。全7種類の明示操作でCAN ID/DLC/データを照合し、人工応答・停止優先・期限・再送なしを確認する。通常監視モードにはsenderを起動しない。隔離試験モードに限り送信端点を起動し、非ACTIVE化や終了時には全体終了を要求する。[従来の検証](../verification/pi-full-operation-host.md)・[明示操作の全経路検証](../verification/pi-web-operation-can-host.md)。

## Web/ROS・F303/F446実コードの同時結合（レビュー版）

従来の人工応答試験の後、同じ非特権隔離名前空間内で `build/pi-three-peer-sil` にCMake Debugホスト試験バイナリを構築し、`--drive-sil-vcan-bridge` を子プロセスとして起動する。Piの実vcan操作・速度フレームを試験ハーネスが仮想2 ms周期へ配送し、F303実Applicationの応答・状態とF446の実模擬メールボックスから得た拡張CANフレームをvcanへ返す。基板側プロセスはCANソケットを開かず、実機定数を使わない。HTTP状態・操作応答と独立の模擬出力を比較する。セッション失効時は新規セッションを取得し、古い入力を再送しない。製品Launch・FW・CAN設定は変更しない。[検証記録](../verification/pi-three-peer-vcan-host.md)。

## 停止専用・F303単体の受信経路検証（2026-12-13、レビュー版）

#214を基準に、`run_stop_only` の人工基板応答をROSトピック直接発行から隔離vcanへの入力に変更した。既存ros2_socketcan receiverをLifecycleサービスでconfigure/activateし、CAN ID・payload・カーネル受信stampを確認する。停止専用とF303単体は別名前空間とし、任意フレーム候補・速度入力の不在も確認する。F303単体ではPOWER_ON受理応答だけでONにならないこと、F446状態の観測履歴が鮮度失効した後も新しいF303 OFF報告だけではONを拒否すること、停止3操作のID/DLC・応答照合を検査する。実機への送信経路・製品コード・安全条件は変更しない。

検証済み: Python構文検査、隔離条件4/4（e4098398c8f24d3a）、F303ランタイム4件・Pi OperationGate/PeerState計6/6（49e7af60ca114d5e）。現行のcolcon実行はROS環境未読込みによるament_cmake探索失敗（job 3f677345f3434635）。登録済みrunnerは別checkout `balancing-bench-operation` (38e8d48) に固定され、未コミットのWeb変更があるため上書き・切替・実行を行わなかった。新規vcan受信経路の実行結果は未確認。現在のcheckoutを対象とする管理者承認済みrunnerとROS環境でcolconおよび隔離本試験を実行する必要がある。物理CAN、書込み、通電なし。

追試: 統合基点 cbfc3c9 の後継 c00a746 であることを確認し、全CMake Debugビルド（job 2713e29f588b4891）と全CTest 136/136（628fba8f77e2450f）に合格。colconに `/opt/ros/jazzy` のCMake prefixを明示する追試ではament_cmakeを発見したが、Pythonのament_package importが失敗（job 845dad0d23854d17）。ROS setupのsourceが必要であり、再インストールや許可コマンド変更は実施しない。過去の固定runnerでのdetached checkout手順は[Gemini修正の検証記録](../verification/gemini-975e893-opt-and-fixes-host.md)を参照。当時は別作業を保全するためvcan本試験を実施できなかった。後継 `5a1a65e` で専用runnerへ移行し、2026-12-13に上述の結合試験を合格確認した。

## 合格条件

| 項目 | 確認内容 |
|---|---|
| 受信 | F303/F446状態・姿勢、カーネル受信stamp |
| 送信 | 操作サービスから実vcan上の拡張CAN ID・DLC・要求番号を観測 |
| 応答 | 不一致拒否、照合済み受理と状態成立の分離 |
| 停止 | DISARMで旧ARMを取消し、遅延応答拒否、DLC0 ESTOP |
| 欠落 | 応答期限切れ、状態失効、自動再送なし |
| 監視Launch | 自動activate、vcan→HTTP、MCAP読戻し、全管理ノード停止 |
| Web鮮度（追加試験） | 状態報告途絶でstale・値消去、新規vcan状態フレームでfreshに復帰 |
| Web全経路 | HTTP全7操作→実vcan→応答照合、停止による取消し・期限超過、HTTP速度→実mux/guard→CAN候補→実vcan、解放・失効・再送なし、全管理ノード停止 |
| 3機器Web SIL | 実F303/F446コードによる電源投入、ARM、模擬駆動、DISARM、電源断、明示FAULT解除、別ARM、ESTOP、Launch終了 |

試験用状態期限1200 ms・応答期限1000 msを使用。実機の確定値ではない。実送信滞留の最悪時間、物理CANの送信完了通知、バスオフ、番号枯渇/再起動、物理機構安全はこの試験の対象外。実CAN送信の有効化は別承認。

[検証記録](../verification/pi-vcan-host.md)。
