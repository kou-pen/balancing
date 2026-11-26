# #77〜#79 統合検証（2026-11-26）

master 0cc9e7bを基準に、#77 e9a3cb0、#78 868a9d4、#79 3ca6372 を検証専用ブランチで統合した。検証対象ソースは397bddf。master・各PR本体は変更していない。

- 競合: CMakeLists、host runner、folder navigation、検証索引。CanEventPollの移動に伴いMotorBenchのincludeと単独試験ソース一覧を更新。廃止ファイルの再混入を防止。
- App 124→107ファイル。翻訳単位57→50（うちCソース8）。
- CMake Debug/CTest 50/50（9f74bb6841d04e4c）、通常/UBSan全件（f7862a7cbd814918）。
- CubeIDE Debug/Release全50 Appソース、0 errors/0 warnings、ARM ELF32（67aa7dc61b734a09）。Release text=69820, data=2828, bss=12216。
- 仕様ID/リンク/CAN表（470 API参照）、CubeIDE設定、Doxygen、全folder navigation sourceリンクの存在、git diff check合格。Doxygen既知の日本語翻訳警告のみ。
- 両ELFのnmで旧状態機械/旧観測ストア/旧Cスケジューラ/旧C試運転、SIL駆動・MotorBenchシンボルが存在しないことを確認。MotorBenchはソースとしてコンパイル済みだが通常起動には接続されず、リンク時に除去される。

## 未解決

実機への通常駆動・試運転の独立起動は未接続。試運転用CANの排他所有、物理停止、USB、IWDGなどの実機検証は未実施。3 PRのmasterへの取り込みは人間の承認後、順次統合して再検証する。

残存Cコード8本は操作入力・モータ通信codec・LQR/配分/旧状態機械・脚PD・Yaw PI・脚運動学・旧観測ストア・姿勢フィルタ。旧状態機械と旧観測ストアの関数は現行製品コードから未使用。型の依存（BMode、BImuSample、BObservedStamps）を解消してから廃止する。現在の仕様と異なる旧姿勢ゲートは現行RobotSequenceへ移植しない。
