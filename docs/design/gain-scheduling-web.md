# 脚長別ゲインスケジューリングの設計比較（未認定候補）

関連 CTRL-LQR-001 / MOTOR-164〜167、Issue #27。既存の[Web設計シミュレーター](simulation-web.md) の「ゲインスケジュール」モード。機体パラメータ・Q/Rを共有し、脚長ごとに物理候補モデルからA/Bを再導出して500 Hzの離散LQRを計算する。既存の固定脚長モードは維持する。実機FW・K_300・ARM許可には接続しない。

## 401 / 411の参照

ユーザー許可により以下を読み取りのみで確認した。

- [Standard401_Balancing / Matlab/k_calc.m](https://github.com/OOEDO-SAMURAI/Standard401_Balancing/blob/main/Standard401_Balancing_Chassis/Matlab/k_calc.m)（blob 2a0b3679）：脚長刻み1 mm、lqrdで2×6ゲインを算出、各成分をpoly2でフィットする。[lqr.cpp](https://github.com/OOEDO-SAMURAI/Standard401_Balancing/blob/main/Standard401_Balancing_Chassis/Core/Operation/Chassis/BalancingController/lqr.cpp)（blob d20371d8）は脚長の二乗を共通計算し、各成分に二次係数を評価する。
- [Standard_411_HIB / feat/damiao-legs-and-balancing](https://github.com/OOEDO-SAMURAI/Standard_411_HIB/tree/241b204ba4bbf7b48c9a684d6dc059aab6220e34) の [lqr.hpp](https://github.com/OOEDO-SAMURAI/Standard_411_HIB/blob/241b204ba4bbf7b48c9a684d6dc059aab6220e34/App/include/app/mechanism/balancing/lqr.hpp)（blob 93d52df8）は2次式をHorner法で評価し、脚長を適用範囲内にクランプする。[lqr_gen.py](https://github.com/OOEDO-SAMURAI/Standard_411_HIB/blob/241b204ba4bbf7b48c9a684d6dc059aab6220e34/Matlab/lqr_gen.py)（blob a6ec04c0）は連続時間コストをZOHで離散化するlqrd相当計算とpolyfit(2)を実装する。

本機の候補では、既存仕様の離散Q/R、500 Hz、左右合計入力、座標・符号を維持する。401/411の周期・質量・ゲイン値・符号補正・接地判定・制御コードをコピーしない。比較する二次式は同じ数学的近似形式だが、数値条件をよくするため脚長を正規化し、平衡脚角も併せて計算する。参照側リポジトリは変更しない。

## 計算・評価

- 脚長の範囲は候補モデルの200〜400 mm以内。整数刻み1〜50 mmで端点を含み、5点以上。既定は5 mm間隔41点。各区間を4分割した161点（うち120点はフィット未使用）で直接LQRを再計算して比較する。
- 2×6のゲインと平衡脚角を並べた13成分を1〜4次多項式（Horner）、通常の等間隔線形補間、差分保存線形補間で近似する。脚長入力はmm、平衡脚角はrad。係数と評価演算はfloat32。範囲外の外挿を行わない。元のLQR・評価モデルはfloat64。
- 多項式は正規化 t=(L_mm-center_mm)*inv_half_range_mm、係数昇順（定数から高次）。テーブルは t=(L_mm-min_mm)*inv_step_mm、区間iを整数変換と上端クランプで求め、f=t-i。通常はy_i+f*(y_{i+1}-y_i)、差分保存方式はy_i+f*delta_i（差分を事前にfloat32で保持）。いずれも13成分について評価する。
- ゲインの誤差は各成分の全検証点での最大絶対値（最小1e-12）で正規化した最大絶対誤差。全12成分の最大値[%]と平衡脚角の最大誤差[deg]を判定。ゼロ付近の点ごとの相対誤差とは異なる。既定許容0.1%、0.01°。
- 理想閉ループのスペクトル半径と、車輪毎tick/脚隔tickの保持＋各入力遅延（既定2/3 tick、各20 tick以下）の拡大線形系を検証する。2 tick遷移のスペクトル半径の平方根を1 tick相当に換算。制限なし、各脚長固定での局所安定条件。直接LQR・近似とも極半径<1、近似による最大極半径の安定余裕（1−半径）の減少10%以内を候補条件とする。全条件を満たす方式から推定演算数、同数なら定数容量の順で選ぶ。該当なしの場合は推奨なし。
- 既存のガススプリング穴間長が仮定ストロークを外れる点を表示する。近似の合格は機構・力学モデルの物理認定ではない。脚長変動中、平衡点移動、トルク飽和・個別軸配分、実機パラメータ誤差、非線形・連続範囲全体での保証は未検証。

## 既定値による計算例（2026-12-11）

候補モデル13.98535 kg、200〜400 mm / 5 mm刻み、41フィット点・161検証点、制御2 ms、脚4 ms、遅延車輪4 ms/脚6 ms。直接LQRの最大理想極半径0.997643997、遅延保持込み0.997646649。以下の容量は13成分と評価用定数の概算、float演算数は比較・整数変換・読み出し・LQR積和を除く推定でありSTM32実測ではない。

| 方式 | 最大ゲイン誤差 % | 平衡角誤差 ° | float演算 | 定数 B | 判定 |
|---|---:|---:|---:|---:|---|
| 一次 | 6.740455 | 0.111293 | 28 | 120 | 不合格 |
| 二次 | 0.888059 | 0.031331 | 54 | 172 | 不合格 |
| 三次 | 0.107640 | 0.002971 | 80 | 224 | 不合格 |
| 四次 | 0.019567 | 0.001470 | 106 | 276 | 合格 |
| 線形補間 | 0.011429 | 0.000294 | 42 | 2144 | 合格 |
| 差分保存線形補間 | 0.011429 | 0.000294 | 29 | 4172 | 推奨 |

差分保存方式は40区間×13成分の基準値と差分をROMに保持する。13成分に共通する区間位置を一度だけ計算し、各成分を1乗算＋1加算で評価する。FMAの有無はコンパイラと実機による。小容量が優先される場合は四次式も比較候補。機体条件が変われば毎回再選定する。

## Web操作・出力

既存URLで「ゲインスケジュール」を選ぶ。物理パラメータとQ/Rの変更後、脚長範囲・刻み・許容誤差を入力して再計算。比較表、全12ゲイン＋平衡脚角の直接値・近似曲線、係数/テーブルを表示する。結果JSONにはモデルのパラメータ、脚長、列順、全候補の評価値と係数、推薦名、physical_verified=falseを保存する。推薦がない場合は方式を強制選択しない。実機書込み経路はない。

## 検証

```sh
python3 -m unittest discover -s tests -p test_gain_schedule.py -v
python3 -m unittest discover -s tests -p test_physical_candidate.py -v
python3 -m unittest discover -s tests -p test_linear_sim.py -v
```

ゲインスケジュール6/6（6df3a51f9a154ebe）：既定比較・float32端点クランプ・遅延拡大系の既知極・不合格条件・再計算・HTTP。固定脚長7/7（71b523b6f8b649da）、既存LQR22/22（d7d6c06fd2de495e）。ブラウザ目視、STM32サイクル・実機は未検証。
