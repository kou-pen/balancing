# 実機非依存の線形モデルと離散LQR

関連：CTRL-LQR-001、T-CTRL-06/07、Issue #8。[状態推定](../specs/control/state_estimation.md)、[LQR/VMC](../specs/control/balance_vmc.md)。

**数学fixtureと未認定の実機由来候補をオフライン比較できる。実機CADから導出した力学モデル、K_300、実機安定性は未検証。** 既存の一定入力モードとCSVの形式は維持する。

## 数学モデルと入力形式

共通状態順：仮想脚傾斜[rad]、その速度[rad/s]、車輪位置[m]、速度[m/s]、Pitch[rad]、Pitch速度[rad/s]。入力順：左右車輪合計トルク、左右仮想股関節合計トルク[N m]。制御周期2 ms。

従来モードは離散A_d/B_dとinitial_state、constant_inputをJSONで渡す。LQRモードは `tests/fixtures/math_lqr_model.json` を例とする。

| JSONキー | 意味 |
|---|---|
| mode / model_kind | lqr / math_fixture または physical_candidate（明示許可） |
| physical_verified | 候補は false 必須。認定済みの入力を受け付けない |
| name / provenance | モデル名と出典。人工モデルである根拠、またはCAD版・物理パラメータ・線形化の出典と仮定 |
| state_order / input_order | 単位付きの固定順序 |
| A / B | 平衡点周りの連続偏差系、6×6 / 6×2 |
| Q / R | 離散LQRの対称半正定値6×6 / 正定値2×2 |
| x_eq / x_ref / u_eq / initial_state | モデル平衡状態、固定制御目標、平衡入力、初期状態（旧fixtureではx_eq=x_ref、候補ではx_eq明示必須） |
| torque_limits | シミュレーション用の2入力絶対値上限。実機保護設定とは別 |
| delay_ticks | 2入力それぞれの整数tick遅延、1 tick=2 ms |
| dt_s / ticks | 0.002 s / 1〜100000 |
| motion_reference（任意） | changes（開始tickと速度m/sの組の列）、max_position_error_m、return_time_s |

平衡点周りの偏差をZOH（零次保持）の拡大行列指数で離散化し、SciPyの離散代数リカッチ方程式からKを計算する。x_refは固定制御目標、x_eqはモデル線形化点であり区別する。u_eq - K(x - x_ref)を要求し、状態更新はx_eq + A_d(x-x_eq) + B_d(u-u_eq)で計算する。motion_reference指定時は位置・速度目標を各周期更新する。未指定なら従来の固定目標。対称性、重みの定値性、有限値、正規化DARE残差、理想閉ループ固有値の絶対値1未満を検査する。

## 実機由来候補の取り込み（未認定）

CAD・実測値から連続モデルA/Bを導出した後、上表と同じ6状態・2入力のJSONを作成する。人工fixtureの数値は転用しない。model_kindをphysical_candidate、physical_verifiedをfalseとし、x_eqとu_eqを明示する。出典はCAD版・物理パラメータ収集票・線形化手順・Q/R・上限と遅延の根拠を記録する。文字列の出典が実際に正しいことはプログラムでは認定しない。

~~~bash
python3 tools/linear_sim.py candidate.json --allow-physical-candidate --scenario delayed --output build/lqr-results/candidate.csv
~~~

明示許可なしでは候補の入力を拒否する。既存5条件の比較に使用できる。出力JSONは model_kind=physical_candidate、physical_verified=false、K_unverified_candidate とする。K_300・FW用設定・書込み機能は出力しない。物理モデルの妥当性、実機安定性、個別モータ制限・遅延・非線形機構は別途確認する。

CADに基づく固定脚長の候補をパラメーター編集から再導出する [Web設計シミュレーター](simulation-web.md) も利用できる。

## 移動位置基準（人工モデル）

例えば `"motion_reference": {"changes": [[0, 1.0], [1000, 0.0]], "max_position_error_m": 0.2, "return_time_s": 0.25}` は、最初の2秒を1 m/s、その後を停止目標とする。変更tickは0から厳密昇順、最後の速度は保持する。初期基準は初期実測位置。FWの `BalanceControl::advancePositionReference` と同じ更新則で、非ゼロ速度時は前回基準と実測位置の差へ速度×dtを加え、ゼロ速度時は前回基準と実測位置の差を保持する（#177で停止位置保持へ変更、return_time_sは設定互換用）。毎周期その差を±max_position_error_mへクリップして実測位置へ加える。制御目標変更でモデル線形化点は動かさない。速度指令のランプ、操作入力経路、非線形力学は模擬しない。各数値は人工例であり実機設定ではない。

LQR CSVの末尾にreference_各状態を追加し、終端行は空白。JSON報告へmotion_reference設定も保存する。従来の一定入力モードCSVは変更なし。

## 比較条件

| scenario | 制御 | トルク制限 | 発行周期 | 遅延 |
|---|---|---|---|---|
| open-loop | 平衡入力固定 | なし | — | なし |
| ideal | LQR | なし | 両方500 Hz | なし |
| limited | LQR | あり | 両方500 Hz | なし |
| held | LQR | あり | 車輪500 Hz / 脚250 Hz | なし |
| delayed | LQR | あり | 車輪500 Hz / 脚250 Hz | 指定tick |

250 Hz脚入力は偶数tickで更新し、次の発行まで保持する。発行時に制限した値を遅延キューへ渡し、初期履歴は平衡入力とする。CSVのrequested/held/appliedは各時刻から次時刻までの区間について要求・保持・適用を区別する。limit_requiredはそのtickの要求が上限を超えるかを示し、保持中に新たな指令を発行したことを意味しない。終端行の入力欄は空白。

## 再現

Python 3.12.3、NumPy 2.2.6、SciPy 1.15.3で実施。専用venvをbuild下に置く（製品FWや標準ライブラリの一定入力モードには不要）。

```sh
python3 -m venv build/lqr-venv
build/lqr-venv/bin/python -m pip install -r requirements-lqr.txt
build/lqr-venv/bin/python -m unittest discover -s tests -p test_linear_sim.py -v
for scenario in open-loop ideal limited held delayed; do
  build/lqr-venv/bin/python tools/linear_sim.py tests/fixtures/math_lqr_model.json \
    --scenario "$scenario" --output "build/lqr-results/$scenario.csv"
done
python3 tools/linear_sim.py tests/fixtures/math_linear_model.json --output build/lqr-results/legacy.csv
```

CSVと同名の.lqr.jsonに入力行列・出典・数学用Kまたは未認定候補K・理想閉ループ極・残差を保存する。physical_verified=false固定。依存なし環境では旧7試験と入力2試験を実行、数値7試験は明示skip。LQR検証時は専用venvで16/16（skipなし）を確認する。

## 実測した数学結果（2026-11-27）

人工モデルは不安定脚角成分、車輪の二重積分、安定な自律Pitchを組み合わせたもの。実ロボットの相互作用を再現しない。初期脚角0.05 rad、位置0.3 m、Pitch 0.08 rad、人工トルク上限各0.4 N m、遅延車輪2 tick/脚3 tick、3000周期（6 s）。

| 比較 | 最終脚角[rad] | 最終位置[m] | 制限要否tick数 |
|---|---:|---:|---:|
| open-loop | 4068.8698 | 0.3 | 0 |
| ideal | -1.00434e-7 | -8.81708e-6 | 0 |
| limited | -1.06518e-7 | -3.58957e-5 | 129 |
| held | -1.02396e-7 | -3.58957e-5 | 129 |
| delayed | -8.35506e-8 | -2.95119e-5 | 131 |

理想閉ループ最大固有値絶対値0.9976634748188532、正規化DARE残差9.60597261125959e-16。16/16数値/入力/旧モード回帰PASS、Ruffチェック・整形PASS、CLI全5比較＋旧モード実行PASS。旧モードの位置積分は2秒後1 m。出力はVM build/lqr-results/。人工モデルの発散値は線形数学モデルの範囲内の計算値にすぎない。制限・保持・遅延下の安定性は固有値では保証せず、この初期値の軌道比較のみ。

## 実機由来候補形式の検証（2026-12-10）

基準 master 6a4dd59。人工行列で候補形式の明示許可・平衡点必須・認定フラグ拒否・出力区分・CLI拒否/許可を確認。Python数値試験22/22（2b3391e985b7468b、skipなし）、CTest110/110（4655ba0be2054581）、仕様720参照・文書リンク PASS。実機由来のA/B・ゲイン算出・実機制御は未実施。製品FW/ROS変更なし。

## 実機物理モデルの残件

CADの節構成・寸法・質量・重心・慣性、車輪半径/減速比、平衡姿勢と入力、ガスシリンダ荷重、摩擦・効率、各モータ実トルク/電流限界、測定した遅延・制御周期を根拠付きで確定する。これらから連続モデルと線形化の妥当性を検証してA/Bを導出する。現行入力形式の状態順と単位は維持するが、人工モデルの行列・ゲイン・制限値を実機認定しない。

この比較は2つの合計入力の制限のみで、6軸の実トルク配分・個別クリップ、移動位置基準・位置誤差クリップの数学モデルは実装済み。観測ノイズ、物理モデルやF446のC++制御との閉ループ接続は未実装。STM32へのゲイン転記・実機駆動を行わない。実機モデルと性能の検証は[制御TODO](../todo/control.md)で継続する。
