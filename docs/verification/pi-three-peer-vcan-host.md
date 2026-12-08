# Web・ROS 2・F303/F446実コードの隔離vcan同時結合（2026-12-08）

対象：BOARD-PI-001、BOARD-F303-001、BOARD-F446-001、PROTO-PWR-001、PROTO-REMOTE-001、BEHAV-001。基準master bc6a0a1（#147）、試験3dee6c781b7ad2962464bac70662ad1069de11a3。製品コード変更なし。

## 構成

既存のWeb・ROS・SocketCAN統合試験を残し、同じ非特権隔離vcan名前空間内で3機器SILを追加実行する。現在のソースから専用CMake Debugホスト試験をビルドし、test_f446_can1_runtimeの --drive-sil-vcan-bridge モードを子プロセスとして実行。PythonハーネスがPiの拡張CAN操作/速度フレームをRAW socketで受信し、ホスト子プロセスへ1フレーム・1ステップずつ渡す。子プロセスはCANソケットを開かない。F303実Applicationを1ms、F446実Application/DriveExecutionを2msの仮想時刻で評価する。F303状態報告はF446模擬受信IRQへも直接配送。F303実送信候補とF446実模擬TXメールボックスの拡張フレームをPythonが実vcanに送信し、実ROS受信・Web応答照合を通す。Web状態と独立した模擬GPIO/モータ/制御出力を照合し、人工応答の注入はしない。人工ADC/IMU/モータ報告は既存SIL模型を使用。

Web入力セッションの250ms実時間期限と基板の仮想時刻は別。試験内の入力期限100msは人工設定で実機採用しない。セッション失効後は新しいセッションを開始し、古い入力は再送しない。通常の製品Launch・実機設定・物理CANには変更なし。

## 確認結果

- 未知状態でARM拒否、先行POWER_OFF、POWER_ON、プリチャージ、主電源・BUS READY、CAN操作元切替。HTTPの受理結果と新しい実基板状態報告を別に確認。
- 新規中立入力、ARM、前後/旋回指令が実ROS mux/guard・SocketCANを通ってF446制御へ到達。実LQR/VMC計算と模擬RS06/C620非ゼロ出力を観測。
- DISARMと再ARM、POWER_OFFによるFAULT、明示POWER_ONで電源復帰後もFAULT保持、明示CLEAR_FAULTによるDISARMED、別ARM、ESTOPによる両基板停止要求。最後はLaunch終了と管理ノード停止を確認。
- 従来の人工応答を使った14試験群も維持。新規実コード結合3試験群とLaunch終了確認を含む最終18試験群、VCAN integration PASS。

## 検証ログ

- colcon 4/4、終了0、job 62b95feaf7094391。
- CTest 102/102、終了0、job b17bafbb7c244d1b。
- 初回隔離vcan job 4fcf10d1bb944b04はHTTP入力セッション失効で失敗。製品の期限を変更せず、試験側のセッション再取得を修正しjob 3e75b99ddcc54380で終了0。Launch終了確認を共通化後の最終job c4eb9371ba20488aも終了0、最終VCAN integration PASS。
- 通常/UBSan全ホスト回帰：全件PASS、終了0、job 2a1040185fae4d58。
- 仕様整合13/7/169/650 PASS。Doxygen job a4d7296caec74df2 終了0（既存の日本語言語警告のみ）。

## 残件

実機用非ゼロ駆動経路、実機用CAN開始/送信設定、実機パラメータ・校正・物理停止は未完了。F303-F446間は模擬IRQ直接配送であり、独立した2枚のSocketCAN端点や実CAN仲裁・送達時間を検証したものではない。ブラウザ描画や実Pi上の性能・機体の動力学も未検証。実機通電・書込み・物理CAN送信なし。製品コード変更なしのためSTM32クロスビルドは再実行しない。
