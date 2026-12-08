# Pi 隔離CAN送受信Lifecycleの一括起動（2026-12-08）

対象：BOARD-PI-001 PI-03/05/07、Issue #110。基準master 142bbc5（#149）、ソース531bd85、試験4718432。

## 実装

monitor.launch.pyが隔離試験モードでreceiver・操作sender・速度senderの3端点を管理する。非root、loとカーネルvcan型vcanbaltestのみ、UP、HTTP loopbackの事前条件を維持する。通常監視にはsenderを起動しない。各端点はconfigure成功後にactivate、全端点のACTIVE遷移を確認してから試験Webを起動する。端点終了・configure/activate失敗・errorprocessing・activeからdeactivatingへの遷移で一回の全体終了要求を出す。試験側からのsender起動・Lifecycle開始操作は削除し、Launchの管理を検証する。

## 検証

- colcon 4/4、終了0（job 71a98fcbe6ee4746）。
- 初回隔離vcan合格（job 860968d4b39f437d）。送信端点の非ACTIVE化で全体終了する試験を追加した最終job f50a7973cd27474c、19試験群PASS、最終VCAN integration PASS、終了0。通常監視のreceiverのみ・MCAP終了、全7操作、速度指令、実F303/F446コード同時結合、全7管理ノードの終了を確認。
- CTest 102/102、終了0（job 6e9361cad67f4e84）、通常/UBSan全回帰、終了0（job 4725a602efcb4e53）。
- 仕様整合13/7/172/659 PASS、Doxygen job 472e0c62bb404c16 終了0（既存日本語言語警告のみ）。

## 限界と残件

これは物理CAN送信やLAN操作を有効化する通常運転設定ではない。送信候補の生成・送信端点管理は隔離環境で結合済み。実機用CAN送信許可、速度/通信期限、操作入力の認証と権限、送信端点の起動失敗・滞留・消失時の実機停止方針、外部ブラウザ、arm64実Pi性能は未検証。Launch終了は物理停止や停止フレームの送達を保証しない。物理非常停止とSTM32側の独立停止は必須。通常監視は既定どおり受信専用。FWコード変更なしのためSTM32クロスビルド再実行なし。実機通電・書込み・物理CAN送信なし。
