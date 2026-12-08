# Pi速度候補のROS結合検証

対象：BOARD-PI-001、PROTO-REMOTE-001、Issue #110。基準master 37177d0、実装 0ea5904、試験 c242d7ac95f255cececc1ba0799b2106abbe72e5。

通常は受信専用。明示した人工試験モードでcmd_velを購読し、MotionCandidateで検査・符号化しmotion_frame_candidateに一回だけ発行する。CAN senderには結線しない。既定の速度上限は0、実機用上限や通信条件は未確定。時刻換算時の誤差で同じstampを再受理しないため、元ROS stampの境界も維持する。状態・操作元の切替、鮮度喪失、操作要求時の失効とF446の安全判定を区別する。

## 結果

- 専用ビルドコマンドでcolcon 4/4 PASS（job c37c63608268491c、終了0）。
- 隔離vcan初回は人工TwistのPython float64型に整数を代入した試験側の不備で終了1（job c99cdd5cf2ff4c52）。float変換へ修正。
- 修正後の隔離vcan 9試験群・最終PASS・終了0（job 6cc78ab81ca14b2d）。人工状態を実vcanで受信、ROS cmd_vel→候補のID/DLC/値・元stamp、重複・古い値・異座標・上限超過・NaN・操作元違い・状態失効での拒否を検査。候補がvcanに送られないことと通常監視に購読/発行がないことも検査した。
- CTest 97/97 PASS（job 5355ab2e18084cc2）、ROS型契約4/4 PASS。ホストC++論理コアには変更なし、通常/UBSan全回帰の基準は#133の記録を参照。

- 仕様整合13/7/153/607、Doxygen（job 014f1594da4b4a5c、終了0）、Git差分検査PASS。

実機・物理CANは未使用。motion候補の実vcan送信、Web/muxからの全経路の結合、実機用安全設定と3機器統合は未検証。
