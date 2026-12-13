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

## 6軸受信監視（レビュー版）

単軸監視と通常運転の操作画面はそのまま残し、独立した `six_axis_monitor.launch.py` を追加した。既存のモータデコーダーと受信キャッシュを6軸で共用する。CAN1（RS06左A/B・右A/B）とCAN2（C620左右）を別の受信ノード・トピックに分離し、両端点のLifecycle ACTIVE後にWebを起動する。片方の受信ノードの異常終了・非ACTIVE化では全体停止する。CANインターフェースの作成・設定・送信は行わない。通常の監視・操作Launchとは別起動、非空の専用ROS namespaceを必須とする。

起動引数は `can1_interface`、`can2_interface`（異なる確認済みインターフェース名）、`rs06_ids`（左A/左B/右A/右Bの順に4個の異なる実機IDをカンマ区切り）、`rs06_host_id`（確認済み主機ID）、`rs06_speed_ranges`（空欄または4軸分の15/50/空欄）、`namespace`（既定six_axis_bench）、`web_host`（既定127.0.0.1）、`web_port`（既定8080）、`bag_dir`、`observation_max_age_ms`（既定250、表示期限）である。C620は現行FWの左右ID1/2。未確認の実機ID・速度範囲は設定しない。通常運転と同じ物理バスでの併用は個別の運用確認を要する。

Web画面 `/six-axis-monitor`、JSON `GET /api/six-axis-monitor` で6軸個別の最新値・受信数・間隔・鮮度・故障・生データを表示。軸ごとの失効、バス単位CANエラーの無効化、別バスの報告混同防止、時計異常・ブラウザでの期限切れに対応する。状態の同時測定、物理停止、独立安全条件の証明ではない。速度範囲未確認のRS06は速度生値のみ、C620はロータ値・電流生値。記録時は `bench/can1/from_can_bus` と `bench/can2/from_can_bus` を同一rosbagに選択し、完全なトピック名にnamespaceが付くことに注意する。

操作POST・CAN sender・速度publisherは追加しない。既存の試運転C ABIはF446内の周期入口であり、Piからの通信契約・独立停止と許可入力の物理経路が未確定なので、通常運転CANを流用して起動しない。試運転の操作接続は別作業。

検証：6軸キャッシュ3/3、既存単軸5/5、Python構文・差分検査合格。隔離vcan runnerは1本の仮想バスのみを使用するため、試験では2受信フィルタ・2トピックからWebへの結合を検査し、製品Launchの同一インターフェース拒否も確認する。実際の独立2バス・製品Launchの正常2バス起動・実ブラウザ・実機・回転は未検証。

2026-12-13：対象 `14b53e171cf67e2994888dd16e130ec513a683e4` の固定runner job `dc9f73f296e44d45` がcolcon 4/4・既存全結合試験・6軸受信結合・同一IF拒否に合格、最終 `VCAN integration PASS`、終了0（59a8aeda85884bb5）。ホスト試験登録後 `4244aca` の全CMake Debug build job `eced716b71b64db2` 終了0、CTest 137/137（c6ca24c1ecb64d6a）。一括run_host_tests.pyは登録のみ。仕様整合・diff check合格。物理2バス・実機駆動・実ブラウザは未実施。

## 試運転画面の明示CAN非常停止（レビュー版）

#224のF446側非常停止受信を基準に、単軸・6軸監視画面に既存DLC0 ESTOPだけを発行できる任意モードを追加。通常は受信専用。回転開始・速度・出力設定・通常ARM/DISARM/POWER_ON/OFFはこのモードでは受け付けない。F446の独立物理停止・安全条件・出力上限・CAN wireは変更しない。CAN非常停止は独立した物理遮断の代替ではない。

単軸 `monitor.launch.py` の追加引数 `bench_estop_can_interface` は既定空（送信なし）。明示指定時は `bench_motor` と観測IF、loopbackの `web_host:=127.0.0.1` が必須。C620では観測CAN2と同じIF、RS06では観測CAN1と異なるCAN2のIFを明示する。通常操作・物理電源試験・停止専用通常モード・人工操作・速度入力との併用不可。RS06ではF446側の認定済みCAN2停止受信設定が別途必要。

6軸 `six_axis_monitor.launch.py` では `bench_web_estop:=true`（既定false）で明示。異なる2観測IF、専用namespace、loopbackが必要。送信先は既存の `can2_interface` に固定する。試験中は別の操作サービスと同一namespaceを共有しない。実機のCAN配線・IFの所有権・物理停止の確認を別に行う。

両モードとも既存 `balancing_can_receive` の型付き `robot/operate` を直接SocketCAN停止専用設定で使用し、追加の読取専用パラメータ `bench_estop_only=true` でESTOP以外をC++でも拒否する。Webも `bench_estop` scopeで同じ制約を適用。HTTP token・loopback・明示クリック・自動再送なしを維持する。操作の受付はCAN kernelへの引渡しであり、TX終端・F446受理・実際の停止の証明ではない。サービス未確認時はボタンを無効化し、物理停止を使用するよう表示。通常の監視・記録、単軸/6軸の受信フィルタを維持。試運転開始用の新規通信契約・独立駆動許可の物理入力は未確定のため、開始操作は追加しない。

検証対象 `7c2ce9d2ce01fe486c724ea4648b3f63032e37e4`。固定runner job `6df9cfb6186d46bf` に既存隔離試験と新規C620製品LaunchのHTTP/ROS/CAN結合を登録。RS06同一IF、LAN公開、通常物理操作併用の拒否、HTTP/直接ROSから非ESTOPの拒否、正規CAN IDとDLC0、自動再送なしを試験。Python構文・仕様整合・diff check合格。初回は新規C620試験に合格したが既存LAN拒否試験でAttributeError（禁止操作オブジェクトのsnapshotを拒否前に参照）。LAN拒否を先行しscopeを起動時固定propertyから取得するよう修正。再試験対象 `04edc87e07b82849cc9ac51343b2f0c32795f07f`、job `ecb63de9e50e4e2f` exit0（573c74118c3746ba）、colcon4/4、全結合試験・新規ESTOP・LAN拒否合格、最終VCAN integration PASS。操作キュー7/7、単軸キャッシュ5/5、6軸キャッシュ3/3、手動入力8/8合格。JS構文のnode --checkはMCPから実行できず、HTTP配信のみ確認。FW無変更のためARM/全ホスト再実行なし。6軸/RS06の2物理IF構成、実ブラウザ、実機停止性能は未検証。実機への送信・通電・書込み・駆動なし。

## 回転開始の次段設計案（未承認・未実装）

実機入力の候補はPi → CAN2 → BenchDebugの周期C ABIとする。通常運転のARM/MOTION_COMMANDは使用しない。CAN1は引き続きRS06機器通信、C620/RS06試運転のモータ送信所有者はF446だけとする。独立24 Vモータ試験はF303のONを前提にしない。Webの開始許可だけで独立した物理許可や遮断を代用しない。

Classic CAN v1の既存データ種別0x20にBenchDebug専用の未使用Register IDを割り当てる案。数値ID・優先度・結果形式はまだ仕様表に追加しない。通常FWは試運転要求を受理しない。

| 要求案 | データ案 | 意図 |
|---|---|---|
| BENCH_SINGLE_PULSE | 要求番号u16、出力float32、予約u16（DLC8） | 起動時に固定された単軸にNmまたはAで一回だけ要求。モータIDや時間・限界を変更しない |
| BENCH_SIX_PULSE | 要求番号u16、符号付き8bit×6（DLC8） | 各軸認定済み限界に対する正規化出力。左A/B、右A/B、左輪、右輪の固定順。-128は予約、±127を限界、0をゼロとする候補 |
| BENCH_RESULT | 要求番号u16、要求種別・処理結果・状態等 | 同周期のC ABI結果を返す。開始受理と実際の回転・停止を区別 |

六軸でfloat32×6を分割蓄積する方式より、一つのClassic CANフレームで同時要求を表現できる正規化案を優先する。ただし1/127刻みの出力分解能が実機校正に十分かは未確認で、採用前に評価する。精度不足の場合は別の表現を再検討する。既存EMERGENCY_STOPは共通であり、開始案の確定を待たない。

実装前に、単軸側も6軸側と同様、独立した外部許可を毎周期消費し、認定済みIWDG・周期連続性・受信/送達監視・停止確認を要求する境界を整備する。開始要求は現在周期に一回のみ、停止優先、拒否・期限超過・応答欠落・再接続で自動再送なし。要求番号は応答照合用であり、送信元認証や再起動越しの完全な再生防止とはみなさない。起動・許可の復帰後は新しい明示操作が必要。CANの送信待ち期限と許可入力・物理遮断の結線は実機条件の認定に従う。

この節はレビュー用候補で、数値ID・ワイヤ契約・出力の採用を承認したものではない。次の作業は独立許可境界の単軸整合と、仕様承認後の送受信コーデック・隔離試験・Web開始操作の接続。

