# F446制御演算の軽量化方針と六節リンク候補

関連仕様 CTRL-EST-001 / CTRL-LQR-001、Issue #27。2026-12-11ユーザー承認方針。初期制御500 Hzを維持し、精度を落として周期を稼ぐ前に、機構固有の解析式・共通計算・事前計算で演算を削減する。現時点で本資料の解析式・LUTはオフライン候補。実機の校正・物理認定・ARM許可とは分離する。

## 優先順と実装条件

| 優先 | 対象 | 方針 |
|---|---|---|
| 1 | 六節リンク運動学 | CADの平行四辺形拘束を利用し、脚長・脚角・ヤコビアンを閉形式で求める。既存の数学fixtureの円交点計算を製品の実モデルと混同しない |
| 2 | 共通計算 | 同じ関節角・脚角のsin/cosとヤコビアンを一周期内で共有。二乗は乗算、定数除算は逆数との乗算。float32を基本とする |
| 3 | 三角関数 | 標準単精度演算を基準に、sinの1/4周期LUT＋線形補間を比較する。cosは位相・対称性を利用。必要な場合のみ採用し、tanの特異点付近を無条件に近似しない |
| 4 | ゲイン | [差分保存線形補間](gain-scheduling-web.md)などの精度合格方式をFlashの定数として保持し、実脚長の平均から評価。500 Hzを維持。実機計測結果に基づき方式を選ぶ |
| 5 | 実時間計測 | DWT CYCCNTで演算単体と制御全体を計測し、標準演算・LUTを同一Release設定で比較。ISR干渉を含む実機の最大周期実行時間、スタック、フラッシュ/RAMを確認する |

ユーザー許可により参照した401の[TrigLookupTable.hpp](https://github.com/OOEDO-SAMURAI/Standard401_Balancing/blob/59cb5993c23c4d21e59b70336d7271791acd6eb1/Standard401_Balancing_Chassis/Modules/ODBVer4Lib/TrigLookupTable/TrigLookupTable.hpp)（blob fb1b73f4）と[実装](https://github.com/OOEDO-SAMURAI/Standard401_Balancing/blob/59cb5993c23c4d21e59b70336d7271791acd6eb1/Standard401_Balancing_Chassis/Modules/ODBVer4Lib/TrigLookupTable/TrigLookupTable.cpp)（blob cba75dd0）はsin/cos/tanを各3600要素のfloat配列に起動時生成し、角度を除算・整数化・剰余で参照する。補間なし、合計43200 B、atan2は標準演算。[vmc.cpp](https://github.com/OOEDO-SAMURAI/Standard401_Balancing/blob/59cb5993c23c4d21e59b70336d7271791acd6eb1/Standard401_Balancing_Chassis/Core/Operation/Chassis/BalancingController/vmc.cpp)（blob d12e3893）でヤコビアン、脚高さ速度、接地力等に使用。当時の実測時間は未取得。401の係数・実機の符号・保護値・テーブルをコピーしない。

## CAD候補の解析式

[Web設計シミュレーター](simulation-web.md)の同軸駆動・二つの平行四辺形候補を使用。q1=leg1側入力角、q2=leg4側入力角、下向き0・前方正の平面角。角度は同じ連続組立分岐で表現する。δ=(q1−q2)/2、θ=(q1+q2)/2。車輪軸WはAから0.220u+0.220vなので、L=0.440cosδ、W=(L sinθ,−L cosθ)。δ>0のCAD候補分岐で、脚長200〜400 mmの評価範囲を使う（機械的安全限界ではない）。

ヤコビアンは dL/dq1=−0.220sinδ、dL/dq2=+0.220sinδ、dθ/dq1=dθ/dq2=0.5。J dqで脚長速度・角速度、J^T [軸力, 仮想脚トルク]で機構入力軸トルク候補を算出できる。L・θ・Jだけならsinδとcosδの2関数、車輪XYも必要ならsinθとcosθを追加。円交点・平方根・atan2・逆行列を脚の閉形式から除去できる。これはモデルの数学的性質であり、実物の原点・向き・角度範囲・干渉・ガタの確認は別途必要。左右のモータ軸伝達、機体座標、車輪の姿勢、IMU角度計算はこの式では置き換えない。

ガススプリング穴中心の相対ベクトルをleg1ローカルで (x,y)+0.052(cos2δ,−sin2δ)、x=0.220−0.0095506、y=0.0541644 と表現する。ℓはそのノルム。dℓ/dδ=−0.104(x sin2δ+y cos2δ)/ℓ、dℓ/dL=(dℓ/dδ)/(−0.440sinδ)。Webモデルでは有限差分から解析微分に変更し、脚長端点でも補助力 F dℓ/dL を計算する。実金具オフセット・ばね摩擦は未取得。

## LUTの候補と数値検証

`tools/sixbar_candidate.py` の候補は0.1°刻みの0〜90°の端点込み901点、3604 B。単精度で象限対称性と線形補間を評価し、正規化済み有限角のみ受理する。Flash定数化は将来のC++実装条件であり、現時点ではPythonの配列。FPUの演算サイクルやFlash待機は未計測。

```sh
python3 tools/sixbar_candidate.py
python3 -m unittest discover -s tests -p test_sixbar_candidate.py -v
```

脚長200.001〜399.999 mm、仮想脚角−1.5〜+1.5 radの24,321姿勢で倍精度ベクトル式と比較した。端点丸めで候補域外になることを避けており、ガススプリングは端点も試験。三角関数単独は±2πの36,001点で評価した。

| 最大誤差 | float32標準sin/cos | float32 LUT |
|---|---:|---:|
| 脚長 [m] | 6.0065e-8 | 2.6387e-7 |
| 車輪位置のノルム [m] | 6.7242e-8 | 4.1982e-7 |
| ヤコビアン成分（長さ行 m/rad、角度行 rad/rad） | 2.6970e-8 | 8.3976e-8 |

LUT sin最大絶対誤差6.5031e-7、ばね長の倍精度座標式との差8.33e-17 m、ばね微分の中央差分との差5.21e-10（内部点）。数値試験は候補モデルの座標整合を示すだけで、実物の精度・全連続域の誤差上限・F446での性能を保証しない。既存 `LegKinematics.cpp` は数学fixtureとして維持。実機向けC++候補のベンチマークは、実機校正と分離した検証構成で行う。

## 検証と残件

2026-12-11：数値比較 cb8496c8fdb84e4a、六節リンク候補4/4 d59e5f946bcb411b（分岐、異常値、速度、仮想仕事、端点含む）、固定脚長7/7 365d3016ec1f4329、ゲインスケジュール6/6 670f7bda6cdf40af。F446製品コード・ゲイン・安全条件・実機書込みは変更なし。実機WCETは未計測のまま。
## C++候補のARMコンパイルとホスト比較（2026-12-11）

`tools/sixbar_bench.hpp/.cpp` に、同一入出力で標準単精度sin/cosと1/4周期LUTを評価する独立C++17候補を追加した。sin/cosの角度変換と象限判定を共有し、XY座標が不要な場合は脚長・脚角・Jだけを計算する。候補域外の角度・非有限値を拒否し出力をゼロにする。製品Appや既存制御ループにはリンクしない。

`tools/build_sixbar_bench.py` は901点をIEEE binary32へ丸めた16進floatリテラルとしてビルド時に生成する（build/配下、Git管理外）。ARMでは読み取り専用の配列となり、起動時の表生成は不要。

```sh
python3 tools/build_sixbar_bench.py
python3 tools/build_sixbar_bench.py --ubsan
python3 tools/build_sixbar_bench.py --arm
```

C++ホスト（通常 e9044188560f4974、UBSan 2f8de146ff5e447f）は24,321姿勢・36,001角度、異常値とXY省略経路を検証して合格。倍精度参照はC++に渡したfloat入力角の独立なベクトル式（前節のPython検証は丸め前の姿勢を参照するため誤差の定義がわずかに異なる）。

| 最大数値誤差 | 標準単精度 | LUT |
|---|---:|---:|
| 脚長 [m] | 4.1193e-8 | 1.8085e-7 |
| XY位置 [m] | 5.5778e-8 | 3.5493e-7 |
| J成分 | 1.8451e-8 | 8.5703e-8 |
| 仮想脚角 [rad] | 5.9605e-8 | 5.9605e-8 |

sin/cosの最大絶対誤差4.655e-7。ホスト通常測定1回の参考値は脚長/角/Jのみで標準5.57 ns、LUT5.48 ns/姿勢、XY込みで標準10.56 ns、LUT17.44 ns/姿勢。x86の測定は実機の高速化の証拠ではない。特にXY込みは標準演算が速かったため、LUTへの全面置換を決め打ちしない。

ARMクロスコンパイル（a556e5ee02294810、GCC 13.3、Cortex-M4 / fpv4-sp-d16 / hard float / -O2 / -ffp-contract=off）で警告エラーなし。製品Releaseと同じCPU/FPU/最適化レベルだが、独立したオブジェクト検証であり製品ELFへのリンクは未実施。逆アセンブルで標準経路にはsinf/cosf、LUT経路にはこれらの呼び出しがないことを確認（両者は出力初期化にmemsetを呼ぶ）。静的data/bssは0 B、LUTは.rodata 3604 B、LUT本体428 B、lookup関数268 B、標準関数276 B。スタック使用量はlookup 32 B＋lut_pair 4 B（コンパイラ静的記録、割込み・呼出元を除く）。標準32 Bにはsinf/cosf等のライブラリ内部スタックを含まない。最終Flash配置・メモリ消費とWCETは実機リンク後に確認する。

実機ではDWTで標準/LUTの各経路（XY省略とXYあり）を同じ入力列・コンパイル設定で比較する。500 Hz全体に余裕があるなら、標準関数のまま運用する選択肢も残す。製品制御・校正・ゲイン・保護条件・実機書込みは変更なし。ゲイン補間・ばね補償・DWTの統合候補と感度評価は [六節リンク統合候補](sixbar-integration-candidate.md) を参照。

