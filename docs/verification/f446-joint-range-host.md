# F446 校正座標での関節範囲評価（2026-12-08）

対象：BEHAV-001 MOTOR-151、CTRL-EST-001、T-CTRL-10、T-F446-04。基準master 1d773f8（#150）、ソース01a2de8、試験1dfcd7d。

## 変更

既存のStateEstimatorConfigに起動固定の任意のJointRange 4軸（左A/B、右A/B）を追加。各範囲は校正済み機構入力角[rad]の上下端と検証フラグ。既存のLegKinematics::motorToJointを共用し、同一周期のRS06鮮度・受信時刻・校正と有限値を確認してから、幾何fixtureの2π正規化前の角度を比較する。片脚の変換は2軸一組なので、その片脚の観測が欠ける場合は当該脚を確認不能とする。別脚の既知範囲外は優先して返す。

ControlCycleはOutsideなら既存MechanismSafety::Unsafe、範囲設定ありでUnverifiedなら上位SafeをUnverifiedへ落とす。Withinでは上位判定を変更しない。NotConfiguredは従来の上位判定を維持し、通常FWはUnverifiedのまま。既存RobotSequenceが一度だけ状態遷移を決定し、範囲外のBALANCING周期ではStopAll・数学指令廃棄、範囲外中のCLEAR_FAULT拒否。初期姿勢/脚長の範囲ゲートは新設しない。実機用の正の駆動許可を生成しない。

## 受入条件と結果

- StateEstimator試験：人工の左右別方向/原点/歯数比、両端を含む区間比較、範囲外、2π折り返し禁止、未設定/未検証/幅ゼロ/非有限値、未来時刻・欠損・古い報告・校正未確認、別脚欠損時の既知逸脱を確認。
- ControlCycle試験：範囲内だけではBALANCINGへ進まない、明示された範囲の不完全設定で上位Safeを引き継がない、推定成功時の範囲外で同周期FAULT・StopAll、解除拒否と条件回復後の別明示解除。既存SILの未設定入力は維持。
- CTest 102/102、終了0（job f9e50226440949a8）。
- CubeIDE管理Debug/Release/BenchDebug・ARM ELF・モード別シンボル、終了0（job a65fffd3c98a42ae）。
- Pi colcon 4/4、終了0（job 1c980d6a65434653）。隔離vcan最終VCAN integration PASS、終了0（job c066329332324e24）。
- 通常/UBSan全ホスト回帰：全件合格、終了0（job 50d560aaf3a64cc0）。
- 隔離vcan：19試験群すべてPASS、最終VCAN integration PASS。CubeIDE各構成は0 errors, 0 warnings。
- 仕様整合13/7/173/663 PASS、Doxygen終了0（job 3d549cf8b5a64f30、既存日本語言語警告のみ）。

## 境界と残件

区間比較は両端を含む数学上の判定とした。実機の上下限・停止余裕・速度依存の制動距離・角度連続性・関節間干渉・CAD六節リンク・独立機構安全の合成は未確定であり、この変更を実機安全保証や運転許可として使わない。新たな安全数値は採用せず、通常DriveRuntimeの空設定・非ゼロ生成なしを維持した。実機の駆動許可設計・可動域設定・校正・通電・書込み・物理CANは行っていない。TODOの実機受入条件を変更しない。独立全体レビューはGeminiへ引き継ぐ。
