# Pi速度指令候補のホスト検証

対象：BOARD-PI-001、PROTO-REMOTE-001、Issue #110。master 1972e9eを基準に、ROSと独立した MotionCandidate を追加（実装 fd60de6、試験 73fae16）。

## 責務と処理

`MotionCandidate::accept(input, state, nowUs)` は同じ単調時計へ換算済みの速度指令一件を検査する。状態は現在時刻のPeerSnapshotを呼出側から受け取る。起動時刻・失効時刻・消費済みstamp以下、未来、期限ちょうど以上、非有限、未設定・範囲外上限、float32変換後の上限超過を拒否する。候補拒否時も妥当なstampを消費する。時計逆行で境界を後退させない。入力の保存・再送・ROS購読・送信は行わない。

人工試験の保守的な候補条件は、新鮮な両基板の状態・電源ON・CAN_REMOTE・故障なし・応答待ちなし。DISARMED/ARMINGではゼロ入力のみ、BALANCINGでは設定内の入力を候補にできる。FAULTでは拒否。中立確認、速度制限、駆動可否は引き続きF446が最終判定する。このPi側試験条件を実機仕様として確定しない。実際の接続では通信断、停止、操作元/セッション変更時のinvalidate、時刻換算・鮮度、送信経路の優先順・滞留・再起動対策が必要。

CAN候補は既存encodeMotionCommandを共用する。ID 0x0880C401、拡張、DLC8、前後速度[m/s]・Yaw角速度[rad/s]のbig-endian float32。実機値は未設定。

## 検証

- CMake全体ビルド、CTest 97/97 PASS（job 9b655a7bbd404fa9）。通常/UBSanの全ホスト試験PASS（job f637235e1f6343aa、終了0）。仕様整合13/7/152/607、Doxygen生成PASS（job 29eda6dea4d64090）。
- 新規試験は人工上限・人工時計でバイト配置、既存復号、起動前/期限/重複/逆順/時計逆行、無効値、上限、全状態×操作元、故障/応答待ち/状態失効を検査。
- 既存隔離vcan回帰7群と最終VCAN integration PASS（job 5ae51b2b098f4c11、終了0）。既存ROS成果物を使用した従来経路の回帰であり、新規速度候補のROS/vcan結合試験ではない。
- 2026-12-08、#132統合済みmasterを取り込んだHEAD 15a9889c36fd9e088c97403f88c09e2282bd98dfで、専用コマンドによるcolcon再ビルド4/4 PASS（job b9e67c75238549bf、終了0）。再ビルド後の隔離vcan全8群・最終PASS（job 817b711629884617、終了0）。新規速度候補のROS接続は未実施。実機・物理CANは未使用。

既存CAN仕様や実機安全条件は変更しない。次は明示試験モードのROS購読・時刻変換・候補発行を接続し、隔離vcanで検証する。実機用上限・実CAN送信の有効化は別承認。
