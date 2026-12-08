# Pi全経路の隔離結合検証

対象：BOARD-PI-001、PROTO-REMOTE-001、PROTO-PWR-001、Issue #110。実装 add8691、試験 3d7817f852c24895f38ae040c97057cc1a189963。#134のROS速度候補実装を前提とする。

## 実装と試験境界

- 通常のmonitor.launch.pyは受信専用のまま。isolated_operation_test=trueのときだけ非root・loとカーネルvcan型vcanbaltestのみ・両方UP・固定CANインターフェース・loopback HTTPを起動前に要求する。
- Web入力は従来の単一セッションと連番/期限を維持。最新の未発行値をHTTP受理時刻のまま100ms未満で一回引渡し、解放・失効で破棄。ROSの試験倍率は1 m/s・2 rad/sで人工値、実機制限ではない。timerは旧指令を再発行しない。
- 実muxとguardは同一名前空間で起動。Web・受信・mux・guardの終了で一括停止。CAN送信ノードはLaunchに含めない。
- 試験ハーネスだけが速度候補をros2_socketcan senderへ結線。人工F303/F446状態をvcanで受信し、HTTP明示操作候補を観測して人工応答を返す。Web明示操作候補自体はこの全経路試験でvcan送信しない（既存の操作サービス→vcan試験は引き続き実施）。

## 検証結果

- colcon 4/4 PASS、終了0（job 8ed4b6c43a6b4cb6）。
- 隔離vcan全12試験群、最終PASS、終了0（job de9d38719a9f495b）。HTTP操作候補・応答照合、HTTP速度→mux→guard→候補→実vcanの拡張ID/DLC/float32バイト、重複・解放・状態失効・自動再送なし、全5 Launchノード正常終了。通常監視終了時にZenoh session close後のpublish警告2件があったが、既存試験と終了条件はPASS。
- CTest 97/97 PASS（job b8e0d5aa86fb458a）。入力キュー単体試験5/5、Python構文PASS。
- 通常・UBSan全ホスト回帰PASS（job 9217aa93ab694f52、終了0、最終「ホスト試験：全件合格」）。仕様整合13/7/154/607、Doxygen生成（job eafe742ee67a4cb3、終了0、日本語言語警告のみ）、差分検査PASS。

実機・物理CANは使用しない。実際のブラウザ操作、F303/F446実装を使う3機器SIL、実機用送信経路・上限・遅延・安全性は未検証。HTTP受理時刻はブラウザ内生成時刻ではない。WebとCANの試験境界を実機用保護と混同しない。
