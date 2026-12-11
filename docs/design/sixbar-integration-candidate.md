# 六節リンク・ゲイン補間・ガスばねの統合候補

関連 CTRL-EST-001 / CTRL-LQR-001、Issue #27。固定脚長の初期実機検証を先に行う方針を維持。製品FWへのリンク・実機ゲイン認定・ARM許可は変更しない。

## C++候補と既存制御への接続予定

| 候補 | 機能 | 将来の接続先 |
|---|---|---|
| sixbar_bench::standard / lookup | 同軸六節リンクのL, θ, J | StateEstimator / LegKinematics |
| sixbar_bench::schedule | 左右実脚長の平均で13成分（12ゲイン、平衡脚角）を差分保存線形補間 | BalanceControlのLqrConfig相当、後続可変脚長 |
| sixbar_bench::springAssist | 同周期のL/Jから穴中心間距離、反力、軸力、機構軸補助トルクを計算 | GasCylinderCompensationのevaluate |
| sixbar_bench::measureCycles | ARM専用、標準/LUTの各経路をDWTで128入力測定 | 非駆動試験用の計測入口 |

実装は tools/sixbar_integration_bench.hpp/.cpp。前段の六節リンク候補を再利用。補間係数は build_sixbar_integration_bench.py が現在のWeb既定モデルから再計算し、float32の16進定数をbuild/へ生成。許容誤差を通った差分保存方式だけを独立検証へ取り込む。Webの任意編集結果をファームウェアへ反映する機能ではない。有限で正の左右実脚長のみ受理、範囲外は端点にクランプしフラグを返す。未校正角度や可動範囲の安全性は別途判断する。

ばねは L/J から sinδ=-J[0,0]/0.220、cosδ=L/0.440 を再利用し、倍角式で穴間ベクトルを求める。追加三角関数不要。F_support=F dℓ/dL、補助トルクは J_L^T F_support。共通回転に対するトルク和は0。製品へ接続する場合は既存GasCylinderCompensationと同じ契約で**補助トルクを指令から差し引く**。重力補償との二重計上を禁止。未装着はゼロ、仮定ストローク外と不正値を拒否する。実物の特性・取付座標・摩擦・方向は未認定。

DWT関数は既に有効なCYCCNTの読み取りのみ。時計を起動・リセットせず、割込みを止めない。128姿勢の演算と出力消費を含む最小/最大/合計サイクルを返す。停止カウンタや加算オーバーフローは拒否。実際の制御周期内へ組み込んでいない。ゲイン補間・ばね補償・全制御ループ・IRQ干渉込みのWCET実測は別途行う。

## 2026-12-11 数値・ビルド確認

```sh
python3 tools/build_sixbar_integration_bench.py
python3 tools/build_sixbar_integration_bench.py --ubsan
python3 tools/build_sixbar_integration_bench.py --arm
```

161点（左右実脚長差20mmを含む）でPython候補との一致、端点クランプ、不正値、ばね未装着・ストローク外、仮想仕事を検証。最大ゲイン絶対差1.90735e-6、平衡角差5.58794e-9 rad、ばね補助力差0.0005951 N（端点は姿勢入力を1µm内側にした）。通常・UBSan合格。ARM -O2 hard-float オブジェクト合格。差分表はrodata 4160 B（評価定数は命令/リテラルに含む）、追加静的data/bss 0 B、schedule 288 B、springAssist 628 B、measureCycles 268 B（各関数セクション）。静的スタック16/64/120 B、ライブラリ内部・割込み・呼出し元は別。製品ELFへのリンク・実機測定なし。

## パラメータ誤差の感度評価

tools/physical_robustness.py は名目設計のスケジュールを一度だけ求め、変化後のプラントに同じ脚長別ゲイン・名目平衡角を適用。各プラントごとにLQRを解き直さない。評価軸は脚長200/250/300/350/400 mm、総質量13/13.98535/15 kg（差は電装質量へ仮配分）、腰軸基準の車体重心高さ−0.10/−0.05/0 m、車体Pitch慣性0.22 kg m²の0.7/1/1.3倍、車輪/脚入力遅延(0,0)/(2,3)/(5,5) tick。合計405条件。各脚長は固定、左右対称、ZOH離散化、脚隔tick保持込みの制限なし拡大系の極半径を評価。飽和あり6秒応答は極半径上位8条件＋名目300mmの9件のみ。初期角度各3°。ばね反力の±20%は固定脚長の角度力学に直接効かないため、伸縮補助力の感度を別に比較する。

```sh
python3 tools/physical_robustness.py --output build/sixbar-bench/robustness.json
python3 -m unittest discover -s tests -p test_physical_robustness.py -v
```

405/405点で極半径<1。最悪は脚長200 mm、13 kg、重心高さ0 m、慣性1.3倍、各入力遅延10 ms、極半径0.998366567。名目からの平衡脚角差0.152301°、6秒後の脚角目標偏差0.147849°、Pitch 0.254692°。時間応答9/9が線形範囲内、トルク制限要求0 tick。300mmの名目ばね補助力129.815 N、±20%で103.852〜155.779 N。固定脚長モデルの角度安定性と伸縮の支持力検証を混同しない。

実行3e3b5f976304444a、回帰1/1 2031ca8dc8dd42d7、スケジュール6/6 8116db331001411f、固定モデル7/7 e48abdbf46ce4cf8。全範囲の保証ではなく離散サンプルの感度評価。連続変化する脚長、動的なばね・摩擦、実際の個別モータ限界、左右非対称、実機校正、Web感度画面は未実装。
## 既存制御器との固定脚長閉ループSIL（2026-12-11）

`tools/run_sixbar_closed_loop.py` は `tests/test_sixbar_closed_loop.cpp` と既存F446の LegKinematics.cpp、BalanceControl.cpp、MotorCommand.cpp をホストにリンクする。Python候補プラントのZOH離散A/Bを倍精度で生成し、C++の制御器・運動学・換算は単精度で評価する。検証用の16:24伝達比と左右反対の符号・任意原点で、既存motorToJointを往復させる。実機校正値を意味しない。

各周期の流れ：候補プラント6状態 → 理想IMU/車輪観測、RS06の人工角・角速度 → motorToJoint → 六節リンク候補L/J → θ_vertical=θ_body−Pitch、同じ速度変換 → ControlSnapshot（fixtureOnly） → 既存BalanceControlのLQR、脚長PD、Yaw PI（ゼロ要求）、VMC、任意ばね補償 → MotorCommand数学プレビュー → 制限後の機構トルクを左右合計へ戻す → 車輪2tick/脚3tick遅延、脚隔tick保持 → 次のプラント状態。位置偏差上限0.2mはSIL仮値。

脚長250/300/350mm、初期脚角・Pitch各3°、標準三角関数/LUT、ばね未装着/装着の12条件×3000tick（合計36000tick）。固定長開始時に平均実脚長からゲインを1回選ぶ。各軸換算と飽和を通るが軸上限・電流換算は人工値。全12条件で飽和なし、仮想脚合計トルク12Nm未満、最大角偏差3.0106°、6秒後の脚角偏差の絶対値最大0.001040°、Pitch絶対値最大0.000111°、独立LQR式との合計トルク差最大3.87e-6 Nm。通常/UBSan合格（552ba5ce00924c88/e31cda0904f941ff）。異常観測拒否・reset後の出力拒否も確認。既存CTest 110/110（job 4d6b78402f564412）。

```sh
python3 tools/run_sixbar_closed_loop.py
python3 tools/run_sixbar_closed_loop.py --ubsan
```

この試験は既存の制御器とモータ換算の数学経路を通すが、StateEstimator本体の鮮度・WheelOdometry・ControlCycle状態機械の実行経路とはまだ未接続（既存の数学fixtureでの試験は維持）。脚長と左右差動をプラントで拘束しているため、脚長PDやばね補償の実物支持能力、可変脚長、非対称動力学を検証したとはみなさない。ばね有無で前後応答が近いのは、共通回転の仮想仕事がゼロというモデルの性質による。製品FW・ARM・安全条件・実機書込みに変更なし。

## StateEstimator / ControlCycle 接続SILと非駆動DWTリンク検証（2026-12-11）

`StateEstimator.cpp` の専用ホストビルド `BALANCING_SIXBAR_HOST_SIL` では、旧円交点fixtureの箇所だけを `tools/sixbar_estimator_sil.cpp` の六節リンクLUT解析式へ切り替える。通常の製品ビルドでは従来経路を維持し、ARMで同マクロを定義するとコンパイルエラーとなる。既存の校正、観測鮮度、関節範囲キャッシュ、WheelOdometry、世界鉛直角変換、RobotSequence、ControlCycle、BalanceControl、MotorCommandはそのまま使用する。候補幾何の失敗時は旧fixtureに戻さない。実機設定や安全状態機械の変更なし。

```sh
python3 tools/run_sixbar_closed_loop.py --cycle
python3 tools/run_sixbar_closed_loop.py --cycle --ubsan
```

前後線形候補の理想IMU、RS06復号済み角/速度と、C620の整数生カウント・整数RPMを入力。C620Motor本体で折返し/連続性、WheelOdometryで換算する。仮定車輪半径50mm、人工減速比19.2、左右符号反転、RS06の人工原点/符号と16:24伝達比。CANの物理送信とIMUフィルタそのものは未接続。既存ControlCycleの2ms周期、ARMセッション、軸別トルク/電流数学プレビューを通す。脚長は250/300/350mm固定、LUT、ばね補償あり、初期角度各3°、各3000tick。ゲインは固定長ごとに開始前に選択。軸別上限は従来SILと同じ人工値。実機ではない。

| 脚長 | 最大角偏差 [deg] | 6秒後脚角偏差 [deg] | 6秒後Pitch [deg] | 軸飽和 | 故障注入 |
|---|---:|---:|---:|---:|---|
| 250mm | 3.01059 | 0.000510 | 0.000217 | 0 | RS06欠測 |
| 300mm | 3.00932 | 0.000068 | 0.000207 | 0 | 候補組立分岐外 |
| 350mm | 3.00823 | -0.000626 | 0.000180 | 0 | 制御周期6ms停止 |

全3条件で初期modelVerified=falseのARM拒否、数学試験用のARMING→BALANCING、同周期FAULT/StopAll/プレビュー破棄、観測復旧後の自動再ARMなしを確認。6ms試験は制御停止と車輪受信途絶の混同を避け、中間CAN報告は継続する（初回は両方の異常を同時注入して意図しない主原因を検出したため試験入力を修正）。最大車輪位置量子化誤差9.99e-7m、速度誤差1.36e-4m/s。通常259c0ca40b1f439d、UBSan17ae7aabeddf4e97。通常ARMコンパイル/専用マクロ拒否5fe51ee940ce4aa0。既存ホストCTest110/110（6d6d4256d08b48bb）、UBSan CTest110/110（7bdd8e87ae6242a6）。脚長の動力学、実機校正、通信ジッタ、現物の安全認定は別。

### 非駆動DWT計測の準備

```sh
python3 tools/build_f446_math_timing_probe.py
```

生成先 `build/sixbar-bench/timing-probe/f446_math_timing_DO_NOT_FLASH.elf`。独立リンク検証用で、製品FWではない。F446 CMSIS startup/SystemInitを使い、PLL・GPIO・CAN・I2C・USB等を初期化せず、DWTを有効にして128入力ずつ測定する。結果はRAM上のvolatile `probe_result` に格納する。最小・最大・合計サイクル、件数、HCLKを記録。運動学4種類（配列順: 標準XYなし/LUT XYなし/標準XYあり/LUT XYあり）、補間、ばね、既存BalanceControl＋MotorCommandの数学演算を測る。制御器試験は人工snapshot、ばねなし・固定ゲインで、全製品処理や状態推定を計測するものではない。計測区間に出力消費・一部入力生成を含む。

リンク検査ca30de374d79478e合格。text20652/data84/bss120 B、ベクタ初期SP0x20020000、Thumb reset0x08000a31。静的シンボル検査でMotorService、CAN/GPIO HAL、状態機械、推定器をリンクしていないことを確認。専用リンカは8KiBの最低スタック余裕を検査するが、実行時最大スタックは未測定。

基板接続時は別途明示承認の後、駆動電源・モータを切り離した非駆動状態で測定する。デバッガから `probe_result.state` が100なら全測定完了、2〜6は失敗（各部位はソース参照）。各統計のcount=128を確認し、total/countを平均、maximumを観測最大とする。core_hzから実時間へ換算する。リセット時HSI（通常16MHz）を使用するため、168MHzでのFlash待機・ART・割込み干渉を再現しない。製品条件のWCET検証とは区別する。実機への書込み・実行は未実施。後続は製品候補の採用審査、実測校正と非駆動計測。
## 通常コードでの明示モデル選択（2026-12-11、先行SIL方式を更新）

前節の専用マクロ方式は当時の検証履歴。今回、`LegKinematicsConfig::model`（既定Fixture）と `LegGeometryModel::CadSixbarCandidate` を追加し、通常のLegKinematics/StateEstimatorから明示選択できるようにした。専用マクロとtools/sixbar_estimator_sil.*は廃止。新規ソースをCubeMX生成プロジェクトへ追加する必要はない。CAD候補は標準float32 sin/cosを採用し、XY座標を含めてL/θ/J/速度を計算。LUTは独立計測候補として維持し、F446で速いことを確認するまで製品経路には採用しない。

候補の200〜400mm相当差角・単一分岐は数学評価域であり、機械的な安全域ではない。別分岐、多回転、非有限値を拒否し、旧fixtureへfallbackしない。StateEstimatorの結果は従来どおりfixtureOnly=true。実機のDriveRuntime::configurationは変更しない。inspectArmConfigurationは候補選択時に左右のLegGeometry未確認を報告し、DrivePathUnavailableを維持する。実機ゲイン・PD・ばねの採用、通常CAN非ゼロ出力は別途承認。

数値検証：test_leg_kinematicsに24,321姿勢の独立倍精度ベクトル式、速度・仮想仕事・異常値・不正モデル・fallback禁止を追加。test_f446_stop_outputで旧fixtureが有効でもCAD候補をARM準備済み扱いしないことを確認。通常/UBSan CTest各110/110（3293a886d1824448 / 5bf0d6f1fe004125）。

通常の製品ソースを使用し、専用マクロなしで `python3 tools/run_sixbar_closed_loop.py --cycle` および `--cycle --ubsan` を再実行（1fedd24ae53149c8 / a6684c13b5434896）。250/300/350mm、計9000tickで最終脚角偏差0.000511/0.000068/−0.000610°、Pitch偏差0.000217/0.000208/0.000192°、人工軸飽和0、故障停止と自動再ARM禁止を確認。実機向けのゲインは未投入。固定長プラント、理想IMU、復号済みRS06、人工校正・軸上限の制約は前節と同じ。

F446 Releaseの既存CubeIDE生成makefileを使用し、`make -C firmware/f446/balancing_f446/Release -j4 all` によりARM ELFを再生成（1ed0fa732c934bf4、終了0）。text95036/data628/bss20176 B。初回の引数なしmakeは既定cleanを実行したため、明示allで再生成した。Debug/BenchDebugの今回の再ビルド、実機書込みは未実施。

レビュー時は通常ソースのモデル選択と物理認定を区別する。P0では固定脚長K_300を優先し、差分保存ゲイン補間の製品周期での更新はP1。ガスばねの補償関数は候補のみ、実機反力・取付・軸符号の照合後に採用判断する。DWT実測、実機機構安全、非ゼロ出力境界は未完。

## 固定K_300の脚長感度・走行応答（2026-12-11）

実機P0で脚長別ゲインを先に有効化することなく、300mmで一度計算した離散LQRのfloat32係数と平衡脚角を全条件で固定した。前節の405条件は実脚長別ゲインであったため、今回と区別する。プラントのみを変更し、同じQ/Rから各脚長のゲインを求め直さない。

```sh
python3 tools/fixed_gain_sensitivity.py --output build/sixbar-bench/fixed_gain_sensitivity.json
python3 -m unittest discover -s tests -p test_fixed_gain_sensitivity.py -v
```

前節と同じ質量3・重心高さ3・慣性3・遅延3条件、脚長5点の405条件を評価。別に名目質量・重心・慣性で200〜400mmの5mm間隔41点×遅延3条件を評価した（123条件）。

| 固定脚長 | 安定点/評価点 | 最大1tick換算極半径 |
|---|---:|---:|
| 200mm | 75/81 | 1.002336854 |
| 250mm | 81/81 | 0.998260380 |
| 300mm | 81/81 | 0.998164855 |
| 350mm | 81/81 | 0.998095639 |
| 400mm | 81/81 | 0.998045278 |

名目の細分化試験123/123安定、最大0.997766189。405条件中の6不安定条件はすべて200mm、車輪・脚指令遅延各10ms、重心腰軸下100mm。最悪は13kg、Pitch慣性0.7倍。最悪8点＋名目300mmで6秒応答も計算。最悪点は角偏差30°には達しなかったが、555tickで入力制限要求があり、極半径>1なので安定とは判定しない。飽和で短時間有界でも線形局所安定性を証明しない。固定K_300による200〜400mm全域の安定性は保証できない。250〜400mmの結果も離散サンプルの評価であり実機運用範囲ではない。実行 c5bf29044fc148e4、回帰1/1 feee83e1e2654f07。

### 固定K_300でのC++走行SIL

```sh
python3 tools/run_sixbar_closed_loop.py --fixed-motion
python3 tools/run_sixbar_closed_loop.py --fixed-motion --ubsan
```

通常のStateEstimator・ControlCycle・BalanceControl・MotorCommand、量子化C620、ばね補償あり、既存の車輪2tick・脚3tickの遅延と隔tick保持を使用。300mmの直接LQRから生成した固定13成分を全試験に使用。250/300/350mmの固定長、初期脚角/Pitch各3°、速度±0.25m/s、加減速各1秒、定速2秒または5秒、前進停止3秒・後退停止4秒。前後速度目標は加減速制限済みの人工入力をmovingTargetへ与え、位置基準は既存ControlCycleの実装で更新する。PS5/RemoteControlService、実際の操作加減速則は本試験に含まない。総計57000tick。評価する速度・距離は筐体相対エンコーダ由来のx_bであり地面変位そのものではない。

| 脚長 | 2秒 前進/後退 m/s | 5秒 前進/後退 m/s | 最終停止速度の絶対値最大 m/s |
|---|---|---|---:|
| 250mm | 0.290004 / −0.289196 | 0.249009 / −0.249087 | 0.000673 |
| 300mm | 0.288515 / −0.287606 | 0.249179 / −0.249137 | 0.000559 |
| 350mm | 0.287180 / −0.286318 | 0.249248 / −0.249296 | 0.000337 |

各定速区間の末尾0.5秒の平均。今回の暫定評価指標は速度誤差10%未満であり仕様の認定閾値ではない。2秒条件は3/3不合格（最大16.0%）、5秒条件は3/3合格（最大0.397%）。短時間条件は診断結果として明示FAILを出力し、長時間の追従は回帰条件。制御経路・故障停止・人工軸制限などの試験実行の合格と短時間追従の不合格を混同しない。

全6条件で初期ARM拒否と人工ARM成立、最大角偏差3.00941°、人工軸飽和0、位置基準誤差最大0.137735m（人工上限0.2m）、最終1秒の移動距離絶対値最大0.001975m、故障時停止・自動再ARMなし。前進の減速完了から次の後退開始まで約0.079〜0.081m戻った。位置基準を固定する既存の停止則による過渡応答であり、開始地点への復帰指令ではない。脚長ずれにより最終Pitchは250mmで約+0.214°、350mmで約−0.185°のオフセット。速度追従の過渡改善と停止時の戻り低減は残件。Q/R、操作加減速条件、位置基準則を比較する際は、倒立余裕と停止仕様を維持する。

通常、UBSan（2c421ec5f4204436）、従来のControlCycle 3/3（4283f24c7b86423b）、制御器閉ループ12/12（f71ecaae7fd84107）合格。固定脚長拘束・理想IMU・人工軸限界、真の接地/スリップ/伸縮動力学未評価。製品コード、実機ゲイン、保護条件、実機書込みなし。




