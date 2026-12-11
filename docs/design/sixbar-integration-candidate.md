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

この試験は既存の制御器とモータ換算の数学経路を通すが、StateEstimator本体の鮮度・WheelOdometry・ControlCycle状態機械の実行経路とはまだ未接続（既存の数学fixtureでの試験は維持）。脚長と左右差動をプラントで拘束しているため、脚長PDやばね補償の実物支持能力、可変脚長、非対称動力学を検証したとはみなさない。ばね有無で前後応答が近いのは、共通回転の仮想仕事がゼロというモデルの性質による。製品FW・ARM・安全条件・実機書込みに変更なし。次の実機非依存作業は、非駆動計測用の呼出し・結果取得手順とStateEstimatorの候補接続境界の整理。実際のDWT計測は基板接続後。

