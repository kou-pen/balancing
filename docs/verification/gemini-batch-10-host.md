# Geminiレビュー一括対応：制御数学・USB・表示・電源観測

対象 Issue #154。基準 master 47c2bf7、先行PR #166 (0f5832a) を含む。2026-12-09。

| 指摘 | 実装 | 検証 |
|---|---|---|
| C1 | StateEstimatorで機体相対角・角速度からPitch・Pitch rateを減算。BalanceControlは鉛直状態を直接参照 | 非ゼロ脚角・角速度の剛体鉛直不変性 |
| C2 | LqrConfigに平衡脚角・平衡Pitch、有限性検査、目標への反映 | 非ゼロ平衡角で両LQR入力がu_eqに一致 |
| C4 | 移動位置基準の積分誤差制限、停止時の指数収束 | 静止車輪に対し1000回走行/停止更新、誤差上限・連続性、既存走行SIL |
| C5 | inspectArmConfigurationに脚符号・歯数比、車輪方向・トルク容量、ガス補償整合性検査 | 各設定矛盾の診断、SIL人工変換値の整合 |
| C8 | 相補係数をgyro_tau_sと実dtから計算、Yaw PIの最大dt、負の重力補償拒否、車輪余力計算の重複除去 | 1/2ms補正、Yaw期限等号、負の補償、既存飽和試験 |
| R5 | USB backend submitに共通受付時刻を渡し上下の期限を統一 | 模擬backendで受付時刻、期限直前/等号 |
| R7 | beginDrainのIRQ無効化直後のDSB/ISB | ARMビルド（実IRQタイミング未測定） |
| 制約-6 | 検証済みの表示チャネルだけ使用、失敗後再試行 | 部分構成、書込み復旧、ApplicationのFAULT主因不変 |
| 制約-10 | 電源状態の同時刻報告をFIFO順で受理 | 同時刻FAULT→ONでもFAULT保留、逆行/期限拒否 |
| F303-11 | 校正設定busZeroToleranceV以内の負のBUS電圧を0に丸める | 人工負オフセット、範囲外拒否、ON低電圧保護 |

C6は既存修正済み（軸別の関節範囲判定）。新規変更数には数えない。

## 検証

- 通常CMake/CTest 103/103、UBSan構成CTest 103/103。全ビルド job 1a9ae5c651334f72 / 2f83091c96eb4d4d、最後に追加した平衡入力・負重力補償試験も両構成で再ビルドし全CTest合格。
- 初回通常ビルドはIndicatorStateのテスト初期化形式で失敗し修正。初回CTestは旧表示永久ラッチを期待したApplication試験が失敗。復旧後も既存FAULT主因が維持されることを確認する試験に変更し合格。
- F446 CubeIDE managed Debug/Release/BenchDebug clean-build、全Appソース/新規ARM ELF/モードシンボル照合 PASS (68eec3ed46384f1d)。
- F303 ARM Debug/Releaseリンク・割込みベクタ PASS (c875eab5f08f4952 / 4c0c6882ab684afe)。Release text 27104 B。

## 判断と残件

位置収束時定数の暫定値0.25秒は操作則として採用したが、実機での安定性や最適性は未検証。gyro_tau_sの人工値0.018秒は2ms時に従来0.9相当、実機値ではない。F303負値許容幅の既定は0、実際の校正値を推測していない。C1は前後平面の座標規約を統一した数学修正であり、六節リンクCAD・取付符号・大角度Euler運動学を証明しない。C5は既存の起動設定診断への追加であり、通常FW非ゼロ駆動経路を完成させるものではない。USB HCD実機復旧・物理IRQ遅延、表示電気的動作、ADC校正、実機周期/閉ループ安定性は未検証。先行#166のSDA物理固着・旧FW新規測定証明も残る。Piの新規変更なし、colcon/vcan未再実施。実機通電・書込み・出力有効化なし。
