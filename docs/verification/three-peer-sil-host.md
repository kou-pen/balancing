# 3機器統合SIL（2026-12-08）

対象：BOARD-F303-001、BOARD-F446-001、BOARD-PI-001、BEHAV-001、PROTO-PWR-001、PROTO-REMOTE-001。基準master deb5df9（#145）、試験 b86a9843810d8c2662ecb801c5ddd150e5127003。製品ソース変更なし。

## 接続

既存のF446模擬HALランタイム試験に --drive-sil-three-peer を追加。F303 Application（1ms）とF446 Application/DriveExecution（2ms）を仮想単調時計で接続。PiのOperationGate・PeerState・MotionCandidate・CanPeerを同じバイナリにリンクし、要求フレームと応答を相互配送する。F303は模擬ADC/GPIO、F446は既存の人工IMU/モータ報告・模擬CANレジスタ・TX終端、PiはROS非依存の実論理層を使用する。物理CAN・SocketCAN・ROSノード・HTTP・実機・動力学はこの試験には含めない。F303の応答/状態は実Applicationの結果から、F446の応答/状態は実送信メールボックスから取得する。仮想配送時刻は実通信遅延ではない。

## 確認した動作

- 通常電池接続の人工設定から最初に明示POWER_OFF、OFF報告、POWER_ON、プリチャージとBUS READY成立。Piは受理応答で状態を更新せず新規報告を待つ。
- SELECT_SOURCE、連続中立入力、ARM、RS06 4軸の模擬送信完了と報告、BALANCING。新規中立復帰後にPi生成の速度指令を6周期与え、RS06トルクフレーム12件・C620非ゼロ電流フレーム6件を観測。数学モデル・上限・物理入力は人工値。
- DISARMで4軸停止・C620ゼロ、別の明示ARMで再開、POWER_OFFによるF303両出力OFF要求とF446 FAULT・非ゼロ出力禁止。同一Pi ESTOPフレームを両基板へ配送し、FAULT保持。
- FAULTからF303へ明示POWER_ONを送り電源を復帰させる。PiからCLEAR_FAULTを送るがF446はSafetyRejectedを返しFAULTを保持、ARM/運動拒否を確認。最後にESTOPで両基板を停止する。

## 新たに確認した未接続

初回の異常リセットfixtureではF303 FAULTの受信によりF446もFAULTとなり、SELECT_SOURCEが拒否された。F446 application.cppのtakeCycleInput(nowUs, sequence.state())はclearFaultAuthorizedを渡さない。Can2ServiceLinkでは既定falseであり、RobotSequenceは明示CLEAR_FAULTかつ解除許可がないとDISARMEDに戻らない。既存の安全条件を緩めず、今回の正常起動fixtureは通常電池接続と先行OFFを使用した。異常復帰の拒否も明示試験として残した。T-F446-04/T-VERIFY-18の解除許可接続・成立試験は別の残作業。

## 検証

- CTest 102/102 PASS（最終実行 request あり、LastTest.log 2026-12-08 12:17 JST）。
- 通常/UBSan全ホスト回帰：全件PASS、終了0（job 4e36f4189e7e4457）。新規3機器SILの通常/UBSanともPASS。
- 仕様整合13/7/167/649 PASS。Doxygen job 350a19d712374298 終了0（既存の日本語言語警告のみ）。

#145のHTTP・ROS・実vcan試験は別試験として成立。今回の3機器SILとそれを同時に動かす統合試験は未実施。実機定数、CAN実時間、物理停止、実機通電・書込みは未検証。すべての実機TODOは未完了のまま。
