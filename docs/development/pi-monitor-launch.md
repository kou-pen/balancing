# Pi 監視・記録の部分起動

対象：BOARD-PI-001（PI-07）、Issue #110。[monitor.launch.py](https://github.com/kou-pen/balancing/blob/b317479052922b88a3bff7fefc5c16c7e79a316a/raspberry_pi/src/balancing_bringup/launch/monitor.launch.py) は受信専用CANノードとWeb状態監視・記録を一括起動する。rmw_zenoh_cppのpeer間直接通信を使用し、routerは不要。CANインターフェースを明示した場合はSocketCAN受信を追加する。送信・操作・速度指令は起動しない。

## 起動構成

<pre class="mermaid">
flowchart LR
    C["balancing_can_receive / 受信専用"]
    V["既存CANインターフェース / 指定時のみ"] --> R["ros2_socketcan receiver"]
    R -->|"from_can_bus / kernel stamp"| C
    C -->|"Zenoh peer / 状態・観測"| W["balancing_web / 監視・記録"]
    W --> B["ブラウザ / LAN HTTP"]
    W -->|"記録受付時のみ"| M["独立rosbag2子プロセス"]
</pre>

- Launchが管理するROSノードはCAN変換ノードとWebの2個、およびcan_interface指定時のSocketCAN受信ノード。RMW_IMPLEMENTATION=rmw_zenoh_cppを指定する。ZENOH_ROUTER_CHECK_ATTEMPTS=-1、peerモード、接続先なし、loopbackでのTCP待受・multicast探索をLaunchで指定する。ROS domainは継承する。物理CANは作成しない。
- 受信ノードのenable_operation_test=false、Webの操作試験フラグなしを固定する。SocketCAN sender、twist_mux、手動指令publisherは起動しない。can_interfaceを明示するとreceiverをconfigure→activateし、Classic CANとuse_bus_time=trueを使用する。指定なしではreceiverも起動しない。入力がなければ未取得と表示する。受信開始失敗時はLaunch全体を終了し、自動再試行しない。
- HTTPは既定でLANから接続可能。記録はユーザーの明示開始のみ。ノードの終了を検知した場合はLaunch全体の停止を要求する。Ctrl-Cによる通常終了では記録の確定処理を待つため、WebのSIGTERMまでの猶予を12秒とする。

## 隔離送受信モード

`isolated_operation_test:=true` の場合のみ、非特権・loとvcanbaltestのみの名前空間・loopback HTTPを検査して、受信と操作/速度senderを一括起動する。3端点のACTIVE成立後に試験Webを開始する。通常起動は従来の受信監視のみ。操作・速度の実機用設定、物理CAN送信、LAN操作認証は未実装。試験の実行方法は[隔離vcan](pi-vcan-test.md)、証拠は[一括起動検証](../verification/pi-runtime-launch-host.md)。

## 起動方法（開発用）

環境を読み込んだ端末で実行する。routerの起動は不要。以下は監視用部分起動であり、実機全体の起動手順ではない。

```bash
source /opt/ros/jazzy/setup.bash
source build/pi-ros/install/setup.bash
ros2 launch balancing_bringup monitor.launch.py
```

| 起動引数 | 既定値 | 内容 |
|---|---|---|
| can_interface | 空 | 既存CANインターフェース（受信のみ）。未指定はSocketCANなし |
| namespace | 空（ルート名前空間） | ノードの共通名前空間 |
| web_host | 0.0.0.0 | IPv4待受アドレス（信頼できるLAN） |
| web_port | 8080 | HTTPポート |
| bag_dir | ~/balancing-bags | 保存先（ホストの起動引数のみ） |

ブラウザは http://PiのIPアドレス:8080/ を使用する。Pi内のみなら http://127.0.0.1:8080/ も利用可能。Ctrl-Cで終了する。

[検証記録](../verification/pi-monitor-launch-host.md)。外部端末の監視は[LAN直接接続](pi-remote-monitor.md)を使用する。基板監視時は対象のCANインターフェースを事前確認し、既存の起動コマンドにcan_interface引数を明示する。Launchはインターフェースの作成、UP、ビットレート設定を行わない。受信成功側の実SocketCAN結合と実機全体起動は未検証。物理バスのACK等のリンク層動作を停止するlisten-only設定ではない。ブラウザ実行はVMのFirefox snap権限制約により保留。権限設定は変更していない。

## 停止専用の実機操作経路（レビュー前）

通常起動は受信専用のまま。明示的な `physical_stop_only` とCANインターフェース指定が揃う場合だけ、既存 `robot/operate` をPOWER_OFF、DISARM、EMERGENCY_STOPに限定して使用する。実CANの使用は別途承認する。人工試験・単軸監視・速度入力との混用を拒否する。Webは引き続き受信専用。

既存コーデックと要求番号・応答照合を共用する。停止だけを非ブロッキングSocketCANへ引き渡し、任意CANフレームのROSトピックを実送信に接続しない。kernel受付を物理停止とは扱わず、自動再発行しない。応答なしのESTOPは非追跡。受信は従来のros2_socketcanが所有する。

colconで変更した2パッケージのビルド、既存ROS操作回帰・vcanガード4件、存在しないIF/試験モードとの混用拒否を確認。新規停止専用vcan試験と既存の全隔離vcan結合試験はPASS（2026-12-12、対象52e3f5f、colcon 4/4 job b65202dcebda428b、隔離vcan job 6bced58166bd49e4、終了0）。専用runnerの作業ツリーに既存の未コミットmotor_bench.js変更を保持して実行した（停止経路のC++/Launch/試験は対象コミットと同一）。停止応答の入力は人工ROSフレーム。実機への送信なし。通常運転用のPOWER_ON/ARM/速度は未接続。

## 通常運転用の型付きCAN操作経路（2026-12-13）

BOARD-PI-001 / PI-05、PROTO-REMOTE-001、PROTO-PWR-001。#208に積層。通常起動は受信専用。停止専用・人工隔離試験に加えて、明示したphysical_operationとcan_interfaceが揃う場合に限り、robot/operateサービスからPOWER_ON、POWER_OFF、ARM、DISARM、CLEAR_FAULT、SELECT_SOURCE、ESTOPを既存Codecで生成して直接SocketCANへ単発送信する。3モードは相互排他、単軸監視も混用しない。実行時に任意CANフレームを送るROSトピックは作らない。受信側は既存ros2_socketcanのkernel timestampを使用する。

非停止操作は同じ周期の両基板状態鮮度・操作種別・応答待ちの検査に加え、送信直前にも状態と応答照合の成立を検査する。送信失敗時は状態を失効し、自動再送しない。停止は旧要求を取消し、状態不明でも送信可能。kernel受付・受理応答・実状態成立は独立。F303/F446の最終判定を省略しない。

| 追加起動設定 | 既定 | 意味 |
|---|---|---|
| physical_operation | false | 通常運転用の型付き操作サービスを物理CANへ結合 |
| physical_motion_verified | false | 通信期限・操作速度上限の認定と明示採用 |
| physical_motion_max_speed_mps | 0 | 認定済み前後速度絶対上限 [m/s] |
| physical_motion_max_yaw_rad_s | 0 | 認定済みYaw角速度絶対上限 [rad/s] |
| physical_motion_max_age_ms | 0 | 認定済み入力生成時刻の有効期限 [ms] |

速度採用時のみcmd_vel (TwistStamped) を購読。既存MotionCandidateで生成時刻・重複・有限値・上限・状態・操作元を照合する。DISARMED/ARMINGでは中立入力のみ、BALANCINGで非ゼロ候補を許可。新しい入力ごとに単発送信し、旧指令の周期再送なし。未認定の速度構成ではPiからARMを要求しない。通信断・復旧時の減速・中立判定はF446の既存処理。設定数値は未採用、CAN送信滞留の実測・物理停止は未確認。Web操作と通常手動muxの結合は別PR、現時点で通常Webは監視専用。F303単体操作の事前検査分離も別作業。

今回の通常操作のvcan結合試験は既存隔離ガード付き試験に追加した（物理CANを開かない）。7操作のバイト列・応答照合・状態失効・停止優先・再送なし、速度の状態/鮮度/重複/上限検査と候補publisher不存在を確認する構成。実行は未確認。このworktreeで管理者用の既存隔離runner起動コマンドが受理されなかったため、既存別worktreeの合格記録を転用しない。実機への起動・送信・書込み・通電はなし。

検証結果：colcon 4/4（ced10958eece498b exit0）、CTest 127/127（bfa3b01c5a60499c）、ROS受信・全7操作候補の回帰PASS（9cf9b0f2b996490cのログ）、受信監視Launch・記録・存在しないIFの終了検査PASS（262088ad5be041f7）、Python構文・仕様整合・diff check合格。初回の環境変数不足・Socket所有者名の置換漏れを修正、Zenoh vendorライブラリとsymlink-installのPython metadata探索パスを明示して再試験した。追加した物理用途の隔離vcan結合試験は未実行。UBSan一括再試験、実機・arm64は未実施。

## F303単体電源試験モード（2026-12-13）

physical_power_bench（既定false）は通常操作、停止専用、人工隔離試験、単軸監視と排他。CANインターフェースの明示が必要。速度設定の採用不可。OperationScope::PowerBenchではPOWER_ONにF303単体の新規状態を要求し、F446の観測履歴がある場合は拒否する。非停止の運転操作は許可しない。全停止操作は状態不明でも許可。正常な通常運転のOperationScope::Robotは従来通り両基板の鮮度を要求する。[F303 PowerBench](f303-logic-bench.md)の物理切離しと認定済み電源設定が前提。Webは監視のみ。隔離vcan追加試験は未実行で、物理CANの送達は未検証。

統合worktreeのROS 2 Jazzy colcon全4パッケージ合格（227e1905a4464331 exit0、13970163114e4345）。通常/UBSan CTest各128/128、仕様整合合格。一括ホストスクリプトの再実行、隔離vcan、実機操作、arm64実機ビルドは未実施。

## 実機用Web明示操作（レビュー版）

BOARD-PI-001、PROTO-REMOTE-001、PROTO-PWR-001。通常運転・F303単体・停止専用の既存型付きROSサービスに対するWebクライアントを追加した。従来の通常監視・人工試験は既定のまま。実機用Webは対応するphysical_operation / physical_power_bench / physical_stop_onlyのいずれか一つと `physical_web_operation:=true`、明示CANインターフェース、`web_host:=127.0.0.1` が揃う場合だけ開始する。既存receiverのLifecycle ACTIVE後に操作画面を起動し、receiver終了・異常遷移時はLaunch全体の終了を要求する。LAN操作・人工手動入力との混用は拒否。実機起動許可ではない。

| Web scope | 操作範囲 |
|---|---|
| robot | 既存全7操作 |
| power | POWER_ON / POWER_OFF / DISARM / ESTOP |
| stop | POWER_OFF / DISARM / ESTOP |

Webの表示・HTTP受付の両方でscopeを制限し、明示操作を一度だけ既存robot/operateへ渡す。CANワイヤ生成、状態・応答照合、最終安全判断は既存C++サービスと基板側に委譲する。HTTP受付・ROS応答・CAN照合済み受理・物理状態成立は別。未確認時に自動再送しない。ESTOPは物理非常停止の代替ではない。速度publisher・任意CAN送信topicは追加せず、未認定の速度設定も採用しない。F303単体では物理的な駆動系切離しが必須であり、F446観測不在だけでは証明できない。

隔離vcan本試験に `tests/test_pi_physical_web_vcan.py` を追加。製品Launchの3 scopeそれぞれでHTTP受付、scope外操作、token/Origin拒否、直接vcanのPOWER_OFF/ESTOP、F303単体のPOWER_ONと応答照合、未観測ARM拒否、速度・任意候補publisher不在、再送なしを検査する。物理CANは開かない。実機起動、LAN経由の認証、実機速度操作、単軸/6軸の試運転入力結線は別作業。

検証（2026-12-13）：初回 `3c5479c` のrunner job `cb1e0a38008347dd` はrobot scope合格後、F303 OFFの一回報告がWebへ到達せず失敗。試験側で受信・状態購読graphの成立と人工対向局の100ms周期OFF報告を追加し、製品コード・安全条件は変更せず再試験した。対象 `102cfb3f8f74bfe3cb793ffe01494bc8e5889038`、runner job `2ce143c86dbf44a1`、colcon 4/4、robot/power/stop全scopeと既存全隔離試験合格、最終 `VCAN integration PASS`、終了0、status=pass、SHA一致（74063a1b10f343f8 / 7f2a0b511e40474d / 069227f0eaf643bb）。runner単体6/6、隔離guard4/4、Python構文、仕様整合、diff check合格。ブラウザの実画面・実機・物理CAN・通電・速度操作は未検証。

## 認定済み通常運転向けWeb手動速度入力（レビュー版）

BOARD-PI-001 / PI-04・PI-05、PROTO-REMOTE-001。通常監視、F303単体、停止専用、隔離試験と混用しない。既存の `physical_operation:=true`、`physical_web_operation:=true`、明示CAN IF、loopback HTTPに加え、`physical_motion_verified:=true` と `physical_web_motion:=true` が揃う場合だけ起動。認定済みの `physical_motion_max_speed_mps`、`physical_motion_max_yaw_rad_s`、`physical_motion_max_age_ms` の正の有限値をLaunch・Web・C++で照合し、同一設定を使用する。既定値は無効。Webからの設定変更は不可。物理条件・認定値を推測しない。

Webの正規化された前後・旋回入力を明示上限で換算し、HTTP受理時のstamp付きTwistStampedを既存 `cmd_vel_manual` → 手動専用twist_mux → `cmd_vel` → C++ MotionCandidate → 直接SocketCAN経路へ渡す。mux期限は認定済み通信期限を使用。人工試験の速度倍率・mux timeoutは実機用に採用しない。任意CANフレームtopic、通常運転以外への速度publisher、C++・FWの安全条件変更なし。

手動セッションは新規中立入力が必須。正規化入力は有限・範囲内・新しい連番のみ、未送信は最新1件、旧値再送なし。Webの既存250msセッション期限・100ms配送期限を拡大せず、認定期限が短い場合は縮める。ブラウザは押下中のみ約60ms間隔で新規要求を生成するため、短い通信期限では入力が成立しない場合がある。ブラウザの生成時刻とHTTP受理時刻は別であり、ネットワーク越しの実機制御の成立を保証しない。Web表示キャッシュの鮮度、ON/BALANCING/CAN_REMOTE、故障なし、操作待ちなしの条件が崩れた場合に非ゼロ入力を破棄する。中立はDISARMED/ARMING時にも既存C++判定に委ねる。状態が復帰しても旧セッションを再利用しない。

ブラウザの解放・離脱、入力途絶、明示停止と操作元切替で旧セッションを破棄し、入力受理済みならゼロ候補を一度だけ用意する。C++の鮮度・状態検査によってゼロ候補も拒否され得る。物理停止を保証する仕組みではなく、既存F446の入力喪失時の減速・中立確認と独立停止が必要。実機起動、物理CAN、速度・期限の認定、実ブラウザ、arm64検証は未実施。

人工時計の既存5件＋新規3件で範囲・換算、中立・非ゼロ拒否・期限・旧入力拒否・停止を確認（d3a47ad84531479c）。Python構文・diff check合格。隔離vcanでは人工上限0.8 m/s、1.6 rad/s、200msで製品Launchを試験する。これらは試験fixtureであり実機推奨値ではない。

検証（2026-12-13）：対象 `d9da003ae3f510bb9366592617088e3e69196d46`、固定runner job `80a55fe28875458e`、colcon 4/4、既存回帰および新規Web速度経路の未認定起動拒否、中立、状態制限、認定上限換算、mux、直接vcan、解放・途絶・停止、旧入力拒否に合格。最終 `VCAN integration PASS`、終了0（ac05d5ec0e8f4bbc）。既存3機器SIL終了時にWebノードのrcl_shutdown二重呼出例外が1件出た（当該試験・全runner終了は0、新規Web速度Launchは各ノード正常終了）。既存終了処理の独立修正・再検証を残件とする。通常CMake Debug build job `7a1c4fd9b7d14427` 終了0、CTest137/137（4b0034a6393144fe）、仕様整合・Python構文・diff check合格。一括ホストスクリプト、UBSan、実ブラウザ、実機、物理CANは未実施。

## Webノード終了時の競合修正（2026-12-13）

BOARD-PI-001。前節の終了時例外は `rclpy.ok()` と `rclpy.shutdown()` の間でsignal handler側のcontext終了が競合する経路。`monitor.py` の終了処理を `rclpy.try_shutdown()` に置換し、context側の排他で終了済み判定と処理を一体化した。node破棄後にcontextを終了する順序を維持する。記録確定・HTTP受付終了・運転条件・CAN契約は変更しない。既存監視Launchの不完全HTTPヘッダ保持中のSIGINT、3機器SIL後のSIGINT、隔離送信端点のdeactivateによる全体終了試験で、Launch終了0だけでなくWeb子プロセスの正常終了ログと二重shutdown例外の不存在を要求する。実機・物理CAN・通電は対象外。

対象 `eea831166369939010be55d16eac0309a59ed16a` の固定runner job `4a0cf77dbc984293`：colcon 4/4、強化した終了検査3経路と全既存・新規Web速度結合に合格、最終 `VCAN integration PASS`、終了0（7790812b0849411d）。二重shutdown例外は今回のログにはない。Python構文、仕様整合、diff check合格。繰返しストレス試験・物理CAN・実機は未実施。
