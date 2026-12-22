# 2026-12-12 24 V単軸・F303ロジック試験準備

Refs #27 / #102 / #110。ユーザー指定：RS06とM3508/C620は24 V安定化電源直結、電源基板を介さない。F303は主電力経路を切り離した独立ロジック試験。機体への組付けなし、48 Vなし。準備のみであり、書込み・通電・回転の承認や合格記録ではない。

## 1. 配線を3試験に分ける

| 試験 | 電源 | CAN | 観測 |
|---|---|---|---|
| RS06 1台 | 適合性を現物FW/型番で確認した24 V安定化電源 | CAN1、1 Mbit/s、拡張ID | Type2/24、生角、速度、トルク、温度、故障 |
| M3508 + C620 1台 | 24 V安定化電源 → C620 → モータ | CAN2、1 Mbit/s、標準ID | ロータ角、RPM、電流生値、温度 |
| F303単体 | 回路図に従ったロジック給電のみ、主電源切離し | CAN2、1 Mbit/s、拡張ID | POWER_STATUS、POWER_RESULT、LED、ADC生値、両EN Low |

モータ試験は電源基板のPOWER_ON/ONを必要としない独立ベンチとする。通常のRobotSequenceや製品ARM条件を変更しない。C620とF303は同じCAN2仕様だが今回は別セッション、別電力経路。CAN H/L/GND・終端・電源極性・電圧を現物で確認する。モータ筐体を固定し、独立遮断・電源電流制限・回生受入能力を確認する。一般の安定化電源が回生を吸収するとは限らない。負荷・高回転・逆転急制動・複数台同時試験は初回対象外。

## 2. 事前ビルドと残る条件

基準master `6a9b2767e57abfbdc967425043504ce1f770c1e1`。VMの `/home/dev-admin/chatgpt-workspace/balancing-bench-operation`。

| 生成物/試験 | 結果 |
|---|---|
| `build/f303-cube-project/LogicBench/balancing_f303_logic_bench_DO_NOT_FLASH.elf` | ARM再ビルド・ベクタ検査PASS、job 639f4418ad8b47c7。人工TX期限5ms。主電力出力無効、IWDG無効、ON拒否。 |
| `firmware/f446/balancing_f446/BenchDebug/balancing_f446_bench.elf` | 増分ビルド終了0、6293f9e66af6439c。既定boardConfig空、操作なし。現時点では回転不可。 |
| Pi隔離vcan | aefb0c63311c422b、終了0、VCAN integration PASS。RS06/C620単軸選択・HTTP・期限切れ・送信なし、電源応答対応、ESTOP/停止取消もPASS。 |

実機でF446から回転させるには、現物motor ID、RS06 host ID/FW、独立停止、許容出力・パルス時間・TX期限を確認し、既存MotorBenchに明示操作元を接続して別承認で再ビルドする必要がある。既存の最大0.5 Nm/A・200msは上限であって今回の推奨出力ではない。Piモータ画面は受信専用、物理CANへのWeb送信は未実装。USB-CANによる独立試験を選ぶ場合も、F446とCANの送信所有権を共有しない。現物型番・ID・入力元が未確認のため今回推測設定・新規駆動経路は追加しない。

仕様検証（13仕様・200 Markdown・723 API参照）、Doxygen（c4db9b3c2fd041f1、既知の日本語翻訳警告のみ）、diff check PASS。製品ソースに変更なし。

## 3. Pi監視・記録

既存の[単軸モータ監視](motor-bench-monitor.md)と[監視Launch](pi-monitor-launch.md)を使う。Pi実機へのインストール・配線は未確認。以下はインターフェース名・IDを確認後に使用する受信専用の例。物理CANの設定・UPは自動で行わない。

~~~bash
source /opt/ros/jazzy/setup.bash
source build/pi-ros/install/setup.bash
ip -details -statistics link show type can
# F303: 通常の状態監視
ros2 launch balancing_bringup monitor.launch.py can_interface:=can0
# C620: ID1が現物と一致する場合の例。上記を終了してから起動。
ros2 launch balancing_bringup monitor.launch.py can_interface:=can0 bench_motor:=c620 bench_motor_id:=1
# RS06: host/motor ID確定後に、motor-bench-monitor.mdの引数を使用。
~~~

通常画面 http://PiのIP:8080/ 、単軸画面 http://PiのIP:8080/motor-bench 。Webでfrom_can_busのrosbag記録を開始・停止。CAN受信専用の観測器は既存通信側のACKが成立する配線にする。Web表示だけで実際の停止や電流制限を判定しない。生ログも保存する（can0は確認済みインターフェースに置換）。

~~~bash
mkdir -p ~/balancing-bench-20261212
# 試験毎に別のファイル名。Ctrl-Cで終了。
candump -L can0 > ~/balancing-bench-20261212/c620-axis1.log
python3 tools/analyze_motor_bench.py ~/balancing-bench-20261212/c620-axis1.log --output ~/balancing-bench-20261212/c620-axis1.csv --interface can0 --motor c620 --motor-id 1
~~~

RS06のログ解析は[既存手順](preassembly-bench.md)に従う。速度範囲未確認なら生値のまま。F303は別名のCANログで0x0840BC03の周期と連番、POWER_RESULTの要求番号を記録する。

## 4. 試験当日の記録（未実施）

| 項目 | 記入欄 |
|---|---|
| 日付・担当者・FW SHA | |
| 安定化電源型番/回生受入可否/電圧・電流制限 | |
| モータ型番・FW・ID・RS06 host ID | |
| CAN配線・終端・インターフェース名 | |
| モータ固定・独立電源遮断確認 | |
| 受信周期、故障、速度/角度・符号 | |
| 明示操作元・上限・パルス時間・停止証跡 | |
| F303ロジック電源経路・主電源切離し確認 | |
| F303 OFF/FAULT、ON拒否、OFF/ESTOP、EN Low | |
| ADC生値・LED・連番・ログ保存先 | |

F303詳細は[ロジック単体試験](f303-logic-bench.md)。ON拒否が期待値であり、主MOSFETの導通・実電圧・プリチャージ・回生・IWDGは未認定。F446の非駆動演算時間確認は別試験。回転時のCAN断や電源断試験は、初回の安全な停止と独立遮断が現物で成立してから個別に判断する。今回実機書込み、通電、物理CANへの送信は行っていない。
