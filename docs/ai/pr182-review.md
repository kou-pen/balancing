# PR #182 独立レビュー依頼（2026-12-11）

## レビュー対象

- リポジトリ: kou-pen/balancing
- VM上の作業フォルダ: `/home/dev-admin/chatgpt-workspace/balancing-bench-operation`
- ブランチ: `feat/lqr-physical-candidate`、[PR #182](https://github.com/kou-pen/balancing/pull/182)（未マージ）
- 検証対象のコードスナップショット: `955f7ba5ab1a0037f79325dddfc79ecbbeef5a0d`
- 比較基準（確認時のorigin/masterとmerge-base）: `6a4dd59f0f37dec6fd3db9df29260c6e605caa5a`
- レビュー時点のHEADを別途記録し、上記コードとの差分を確認する。本レビュー引継ぎの文書コミットは後続する。masterだけのレビューではPRの差分を見落とす。

このファイルはレビュー依頼であり、第三者によるレビュー結果ではない。以前のGemini指摘は[対応表](gemini-review-status.md)を参照し、未修正の再発を調べる。[全体レビュー引継ぎ](review-handoff.md)とAGENTS.mdの安全・権限・仕様の規則を適用する。今回の目的はP0固定脚長倒立・走行のための未認定候補の妥当性と、F446/F303/Piを含む全体の有効化前の欠陥発見。レビューのみ行い、ソース変更・マージ・実機操作・書込み・物理CAN送信・未検証値の設定はしない。

## 現在の区分

| 範囲 | 現時点 |
|---|---|
| F446通常ソース | 六節リンク解析式の明示選択、推定器への接続を実装。既定fixture、候補はARM準備未認定、fixtureOnly維持 |
| オフライン設計 | CAD候補・線形力学・LQR設計Web、ゲイン補間、LUT、ばね補償、感度評価 |
| 独立SIL | 既存StateEstimator/ControlCycle/RobotSequence/BalanceControl/MotorCommand、人工観測・軸限界、固定脚長プラント |
| 未採用 | 選定Q/R、LUT、ゲイン補間の製品周期更新、ばね補償の製品接続、停止位置補正 |
| 実機依存 | 実物の幾何・原点・符号・質量/慣性・実軸制限・K_300、DWT/WCET、物理安全、通常非ゼロ送信、F303/Pi有効化 |

P0は固定脚長。P1可変脚長・P2ジャンプの完了条件は変更しない。

## 重点レビュー項目

| 優先 | 観点 | 入口 |
|---|---|---|
| 1 | 六節リンク拘束、組立分岐、±π制約、Jの微分・仮想仕事、実機座標へ変換できる根拠 | [脚運動学](../design/leg-kinematics.md)、LegKinematics.cpp、StateEstimator.cpp |
| 2 | 車輪相対角と地面変位、Pitch/脚角・左右トルク符号、慣性/重心・平衡点、連続/離散モデル、入力保持と遅延 | tools/physical_candidate.py、linear_sim.py、[Webモデル](../research/simulation-web.md) |
| 3 | K_300と脚長別Kの区別、Q/R選定の過適合、線形極と飽和付き時間応答、個別軸負荷、固定脚長の制約 | tools/fixed_gain_sensitivity.py、physical_robustness.py、tune_fixed_gain.py、[統合候補](../research/sixbar-integration-candidate.md) |
| 4 | ばねの実機反力・取付・伸縮補助の符号、支持力と押し戻し、二重計上、実軸制限 | tools/sixbar_integration_bench.cpp、既存GasCylinderCompensation |
| 5 | float32近似、テーブル境界、ゲインの相対誤差指標、近似前後の点ごとの安定余裕、DWT計測と実機WCETの区別 | [軽量化](../research/f446-computation-optimization.md)、[ゲイン補間](../research/gain-scheduling-web.md)、tests/f446_math_timing_probe.cpp |
| 6 | 停止位置固定の契約、補正時のトルク段差、通信失効・中立・再ARM、候補が製品経路に混入しないこと | tools/stop_reference_candidate.py、BalanceControl.cpp、ControlCycle.cpp |
| 7 | ARM条件、fixtureOnly、停止優先、期限・CAN送信終端、機構安全・独立停止、I2C/USB/IRQ、電源・Web/ROS操作境界 | [全体レビュー引継ぎ](review-handoff.md)、docs/specs/、F446/F303/Pi実コード |
| 8 | Web APIの入力検証、候補のエクスポート、実機設定との分離、ブラウザ未試験、テストの独立性・合否の意味 | tools/simulation_web.py、simulation_web.html、tests/test_*candidate.py |

一般論より再現可能な欠陥を優先する。既存仕様との不整合と、仕様変更が必要な提案とを分ける。特に人工verifiedの試験値を実機の認定と混同しない。下記の既知限界は「解決済み」と見なさず、根拠と影響を独立に再評価する。

## 既知限界・数値の読み方

- CAD候補の13.98535kg等は仮定を含む。現物の車体前後重心、実効車輪半径、減速比、左右個別軸、ばね力と実機支持力は未確認。
- 従来固定K_300は399/405安定、Q/R選定候補は405/405、別の96条件も96/96。固定脚長サンプルの線形極であり、可変長や全範囲の安定性保証ではない。全405条件で軸飽和込みの時間応答を実施したわけではない。
- 走行2秒の最大平均速度偏差16.00→0.36%。定速末尾0.5秒の平均であり瞬間最大値ではない。定常Pitchずれ最大0.319°、戻り約52mm。停止補正候補は別の24条件で62.10→41.82mm、最大20mmの基準ジャンプと0.147Nmの車輪要求トルク段差。製品未採用。
- 24,321姿勢の数値比較はCAD候補の閉形式の照合であり、現物精度ではない。LUTと標準演算のF446実測は未実施。独立ELFはHSI条件であり168MHzの全制御周期WCETではない。
- SILは固定長・左右対称・理想IMUと復号済みRS06・量子化C620・人工軸限界。接地摩擦・伸縮・Roll/Yawの動力学、実PS5入力、物理CAN送信、実機停止は対象外。
- WebのHTTP試験はあるがブラウザの表示・JS動作は未確認。Webシミュレーターと実機Pi操作Webは別物。

## 証拠・再現・提出形式

最新の再検証は[PR #182レビュー前の検証](../verification/pr182-review-checkpoint.md)に記録。詳細は各設計・過去検証記録へ。校正の作業順は[実機設定・校正](../development/physical-calibration-plan.md)。変更がない基板の過去の実機非依存試験と今回の再実行を区別する。

レビュー報告の保存先は新規ファイル `/home/dev-admin/chatgpt-workspace/gemini_review_pr182.md` を推奨する（過去のgemini_review_report.md等は上書きしない）。

報告は以下の構成で日本語で作成する。

1. 対象HEAD・比較基準・確認したファイル、実行した試験と結果。
2. 指摘一覧（重大度P0/P1/P2、実機依存の有無、ファイル/行・仕様ID、再現条件、実影響、最小修正、受入試験）。
3. 過去指摘の再発、候補データ/安全設定の混入、テストで未検証の範囲。
4. 実機なしで修正できるもの、実物の測定/承認が先に必要なものを別表にする。
5. P0の次の作業順。新規診断・抽象化・可変脚長開発を不要に増やさない。

指摘がない場合も、確認範囲と証拠、未確認事項を明記する。レビュー合格を実機運転許可としない。
