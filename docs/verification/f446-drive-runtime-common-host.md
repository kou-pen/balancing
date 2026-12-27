# F446 通常FWとSILの周期実行共通化（2026-12-08）

対象：BOARD-F446-001、BEHAV-001、T-F446-03/04/08〜10。基準master 779f834（#148）。ソース8b36326、試験5bedb74。

## 変更

通常FWのDriveRuntimeとホスト専用のDriveRuntimeは、従来からDriveExecutionの制御・状態遷移・送信調停を共有していたが、実行オブジェクトの結合、操作目標更新、周期処理後の状態反映、背景処理、終端配送が別実装だった。今回DriveExecution.hpp/.cppにDriveRuntimeExecutionを置き、これらを共用する。既存のMotorService/CanTxSchedulerの所有権は変更しない。初回結合後の差替えは禁止。駆動側の結果は呼出側に返し、通常FWには試験専用の結果保持領域を追加しない。

通常FWは空のDriveControlConfigと、既存の明示停止専用設定時に限る生成関数なしの結合を維持。ホスト側はtests/silの既存人工設定と生成関数を使用。制御アルゴリズム、状態遷移、CAN ID、周期、送達期限、実機安全条件は変更しない。数学プレビューのfixtureOnly制約も維持する。

## ソース境界

初期案では試験用の型を条件付きコンパイルで製品ソースへ移したが、全ホスト回帰の既存ソース境界検査で不合格（job d39c06ddd43740a4）。この案は破棄し、従来どおりのアダプタ分離・リンク選択を維持する構造に修正。静的検査は共通実行を呼ぶ構造へ更新するとともに、試験用型・マクロ・ヘッダ・生成関数のAppへの混入禁止を維持・拡張した。通常ARMバイナリにMotorFramePlan::compose、initializeDriveSil、driveSilObservationがリンクされないことも確認。

## 検証

- ソース境界、CTest 102/102（job 9b60a5f4e1de4b39）、通常/UBSan全回帰（job 78a3953480a44836）、全終了0。
- CubeIDE管理Debug/Release/BenchDebugの全Appソース・ARM ELF・モード別シンボル、全構成0 errors/0 warnings、終了0（job 05ba60f7ac744da9）。
- Pi colcon 4/4（job 52f8d930593343ed）。Piソースは変更なし。最終構成で隔離vcan 18試験群、Web/ROS/3機器実コードの結合、最終VCAN integration PASS、終了0（job e6500d46043f4263）。
- 既存通常停止専用の既定無効、SILの通常運転・故障注入・明示FAULT解除・別ARMを回帰確認。
- 仕様整合13/7/170/659 PASS、Doxygen job 1637ee25503c45b7 終了0（既存日本語言語警告のみ）。

## 残件

これは実機非ゼロ駆動の有効化ではない。実機用の校正・ゲイン・上限、独立機構安全判定、実機用生成境界は未接続。人工fixtureの許可を実機に昇格させず、実機依存作業として保留する。実機への書込み、通電、物理CAN送信なし。TODOの完了条件は変更しない。



## 2026-12-13追補：駆動フレーム生成異常と停止経路の分離

BEHAV-001、BOARD-F446-001、T-F446-04/08/10。#191の非線形CAN SILを基準に、DriveExecution::stepで駆動フレーム生成が失敗した場合にもMotorPeriodicTx::queueZeroを必ず評価するよう修正。従来は停止プレビューの生成失敗により短絡評価でゼロ予約まで省略された。停止用の固定0x200ゼロは既存所有者が予約し、成功時だけ対応するプレビューを公開する。非ゼロ生成関数を停止処理には呼ばない。4軸停止、旧周期指令破棄、次周期FAULT、送信終端管理は従来経路を維持する。校正・安全閾値・周期・通常FWへの非ゼロ接続は変更しない。

ホスト専用DriveSilProfileに生成境界の故障注入を追加。正常6周期の非ゼロ模擬送信後、以降の生成要求すべてをEncodingFailedにして、同じ周期の4軸Type4・車輪0x200ゼロ、非ゼロなし、次周期FAULTとゼロ継続を確認。修正前のゼロ送信検査失敗（c07e30c6d56d4a3f）、修正後PASS（b0677598d7184692）。通常CTest115/115（04b1d17409654897）、UBSan CTest115/115（6df5800ea1a9427e）、変更TUのCortex-M4クロスコンパイル（001415f4c00b4bfe）、仕様整合（ae2a0adae759428f）合格。全ARM ELFリンク・一括run_host_tests.pyは今回未実施。模擬送信終端であり実機の停止・安全性は未確認。書込み・通電・物理CAN送信なし。

## 2026-12-13追補：制御設定不備でARM開始を拒否

対象：BEHAV-001、BOARD-F446-001、CTRL-LQR-001、T-F446-04。基準master 5cd4c15、ソース102ad74、試験da0fe0e。

従来の BalanceControl::initialize は装着済みガスばねの検証と脚長取得のみを判定していた。構築時 configValid_ が false でも上位が modelVerified を true として渡せば、ControlCycle は ARMING に進めた。compute はその設定を拒否するため、最初の計算周期で初めて失敗する。既存の検証済みパラメータがARM受理前に必要という仕様に従い、initialize の冒頭で構築時の configValid_ を再利用する。既存 ControlCycle の initialize 失敗時の modelVerified=false を通して、RS06 Enableを要求する前に拒否する。閾値・姿勢・脚長の許容条件・ゲイン・CAN・実機駆動許可は変更しない。未装着ばねは従来通り補償なし。

test_f446_sil_control_cycle に10種類の不備（LQR未検証/NaN/位置誤差上限、脚PD未検証/負値、Yaw PI未検証/積分上限、車輪上限、位置参照時定数、装着済みばね未検証）を注入。正常推定かつ上位人工interlockが全trueでもDISARMED/StopAll、ARMセッションなし、数学トルク/指令なし。後続の再ARM要求・人工確認でも開始しないことを確認。従来の正常ARM・停止・FAULT解除試験も維持。

CMakeビルド終了0（job 7b1cdecb8d9d4e74）、CTest 110/110（44c6317636c440e9）、対象SIL実行PASS（5994dfd182464943）、仕様整合（767d49be67c9403d）とdiff check合格。実機・基板への書込み・CAN送信なし。通常FWの非ゼロ駆動生成経路は未接続のまま。
通常/UBSan一括ホスト試験 `python3 tools/run_host_tests.py` も全合格・終了0（job 3c82781719584689、状態確認 e4bf00d375664cc9）。ARMクロスビルド・実機は今回未実施。

## 2026-12-13追補：未結合の駆動経路をARM拒否側へ接続

BEHAV-001、BOARD-F446-001、T-F446-04。基準master 5cd4c15。DriveRuntimeExecution::stepの未結合分岐では停止送達のないCLEAR_FAULTを拒否していたが、上位のdriveLimitsVerifiedをそのままControlCycleへ渡していた。既存契約「未結合時は非駆動」に従い、この分岐ではdriveLimitsVerified=falseを強制する。観測・操作目標更新、既存の停止専用・SIL結合経路は変更しない。新規安全閾値・実機非ゼロ経路は追加しない。

既存stop_output --readinessに人工fixtureを追加。正常な6軸推定、検証済み数学設定、上位全interlock true、人工ARM確認、複数回ARM要求でもCAN未結合ならDISARMED/StopAll、ARMセッションなし、数学指令/フレームなし。修正前にDISARMED assertionが失敗することを実証（f9632b148d0e41f8）。修正後CTest110/110（837ef8a196244414）、UBSan CMake/CTest110/110（d5780f7f80774435）、変更TUをGNU++17 Cortex-M4 hard float -Os -Werrorでクロスコンパイル成功（2de55b46f00a4057）、仕様整合（42971af590ea4e4d）。全ARM ELFリンクおよびrun_host_tests.py一括はこの枝で未実施。実機書込み・CAN送信なし。

## 2026-12-13追補：実機用途の数値経路とSILの分離

ユーザー承認の実機移行優先順1に対応（BEHAV-001、BOARD-F446-001、CTRL-EST-001、CTRL-LQR-001、T-F446-04/08/10）。基準は統合版＋レビュー修正PR #205 e2e49e8。DriveControlConfigに起動固定のControlDomainを追加し、StateEstimator、BalanceControl、MotorCommand、MotorFramePlanで同じ用途を使用する。既定は従来のFixture。Physicalの推定は左右両脚のCadSixbarCandidate選択と実機幾何照合geometryVerifiedを要求し、数学fixtureの円交点幾何では成立しない。既存の原点/方向/減速比、ゲイン、換算・上限の認定条件を維持する。推定・制御・変換・フレームのfixtureOnlyは当該インスタンスの起動用途に由来し、各段で不一致を拒否。変換器の用途違いもARM前に拒否する。用途フラグはデータの由来の契約であり、実測の証明や独立した安全機構ではない。通常の計算式、CANプロトコル、上限、状態機械、停止経路は共用・維持。

今回の範囲は実機用途の数値経路から未送信のフレーム集合まで。productionRuntimeConfigは空、通常DriveRuntime::bindは停止専用、DriveExecutionの非ゼロ送達境界は未変更。DrivePathUnavailableと独立機構安全未接続を残す。物理データの採用・独立機構判定・通常CAN所有者への駆動結線は次段。SIL試験のverified値は製品へ転記しない。

追加試験：test_f446_sil_control_cycleで人工六節幾何・6軸観測→実機用途推定→既存状態機械→LQR/VMC→6軸変換→4 Type1＋1 0x200符号化までを直接検証。幾何未照合、旧fixture、用途不一致を拒否。機構UnverifiedでARMINGを保持し、全4軸確認のみではBALANCINGに進まない。人工Safeで遷移、次周期に非ゼロ候補、Safe消失でFAULT/指令なし。test_f446_motor_frame_planで用途ごとの同じバイト列、相互拒否、停止ゼロを検査。初回試験でUnverifiedのARMINGを拒否と誤記したため既存RobotSequenceの契約へ試験を修正（706d984c25ba43cb）。安全状態機械は変更していない。

通常CTest124/124（78507f9498ed401c）、UBSan CTest124/124（64b4c4bc77a64e69）、F446 CubeIDE Debug/Release/BenchDebug全構成ARM ELFリンク・排他検査PASS（e1e0b866ef5e491f exit0、3e91815c1e58412f）、仕様整合（f3b64949a54749a9）、diff check PASS。run_host_tests.py一括再実行は未実施（新しい試験の登録は更新済み）。実時間・独立機構安全・実機パラメータ・物理停止・非ゼロ送信・実機書込み・通電は未検証/未実施。

## 2026-12-13追補：実機用独立機構包絡

BEHAV-001、CTRL-EST-001、BOARD-F446-001、T-F446-04。#206（6afea1c）を基準に、StateEstimatorConfig::mechanismで停止余裕・成立速度・観測期限を起動固定設定に追加。jointRangesの4次元直積全体の衝突なしと、誤差・遅延・停止移動を含む各軸の最悪余裕を実機確認した場合のみverified。数値の既定値なし。実機用途の周期では現在の生RS06角/速度を校正座標に変換し、全軸が内側の厳密区間・速度上限・鮮度を満たした時だけSafe。既知逸脱を欠測に隠さず、未確認設定は上位Safeで代替不可、上位Unsafeは維持。姿勢・脚長・LQRの成立から安全を推測しない。SILの人工interlockおよび既存RobotSequenceを維持。実機への適用条件は[物理校正計画](../development/physical-calibration-plan.md)。通常送信経路・製品空設定は未変更。

人工単体試験で未認定・無効余裕・速度境界・逆符号と減速比・鮮度境界・既知逸脱優先を検査。人工結合試験で上位SafeのみではARMINGから遷移不可、認定包絡では既存ARM確認後に指令候補を生成、速度逸脱でFAULT・指令なし・自動復帰なし。通常CTest124/124（c58c37cfad374226）、UBSan CTest124/124（5431c997af454d39）、CubeIDE Debug/Release/BenchDebug ARM ELF全構成合格（job 6082e09f71e14100 exit0、8145edebee6a4dcc）、仕様整合（4c06382e7ca9485e）、Doxygen（667e9e93068a41c6）、diff check PASS。run_host_tests.py一括再実行、実機衝突範囲・停止距離の認定、WCET、実機駆動・書込み・通電は未実施。

## 2026-12-13追補：通常FWの物理用途CAN結合

BEHAV-001、BOARD-F446-001、PROTO-RS06-001、PROTO-C620-001、T-F446-04/08/10。#207（ad9ceb3）を基準に、F446RuntimeConfig::outputで認定済み実機出力採用と独立送信期限を明示する。既定productionRuntimeConfigは空のまま。bindPhysicalは固定設定、左右幾何・校正・換算・ゲイン・上限・停止包絡、CAN軸割当、IMU設定、IWDG、操作設定、実測期限の形式を検査し、実際のMotorServiceのID/hostも照合する。不成立時は受信または既存停止専用結合を維持する。駆動結合成立後も新規TIM7 ticket/CAN回収世代、IMU・電源・モータの現周期観測、IWDGの更新実績、選択元の中立確認後の操作鮮度（ARM受付時）、ControlCycleの全状態推定と独立機構判定を要求する。IWDGの更新失敗は起動期間内の駆動拒否とする保守的な判断。操作元喪失後の既存減速とFAULT解除条件を維持。実機用途のフレームだけを既存MotorPeriodicTxに渡し、SIL人工コールバックを実機へ渡さない。ARMINGはトルク指令なし、RS06 4ms/C620 2ms、独立停止処理と送信終端を共用。物理停止の証明ではない。

ホストの人工物理用途設定で同じbindPhysicalを使用し、正常6軸送信（12脚フレーム・6共通車輪フレーム）、E-STOP時4軸Type4と車輪ゼロ、FAULT保持を確認（8d16efe4b0e841b5）。中立確認前ARM、出力未認定による停止専用へのfallback（4effdccf16584896）、IWDG未結合（30cc7caa25df498e）ではType3も非ゼロも拒否。固定条件の複数異常も検査。通常/UBSan CTest各127/127（546483656b2d429e、0aa244ea549a4f4a）、CubeIDEモード検査単体26/26、全3構成ARM ELFリンク（707286e4abb24e8b exit0、a0ea6b2a6dfb44de）、仕様整合（9ae4f32a1e9f4eff）合格。初回のホストリンク不足を修正。旧ELF検査は通常にもMotorFramePlanを禁止していたため、通常のみ許容しBenchDebugには禁止、SIL専用シンボル禁止は全構成で強化。ホストのビルド設定を対応。ARMビルドは空の製品設定のビルドで、認定済み実機設定を入れたELFや実機WCETの検証ではない。一括ホスト試験 job 33b7a629f5c641b0 は終了コード0（合格）。統合Pi/vcan、実機値の認定・採用、支持治具での物理停止検証、実機操作・書込み・通電なし。
