# Pi ROS 2インターフェースの検証（2026-12-07）

対象：BOARD-PI-001、PROTO-PWR-001、PROTO-REMOTE-001、Issue #110。master 046d735（#112統合）から、balancing_interfacesパッケージを追加した。ROSノードの実行・CAN送受信は含まない。

## 実装範囲

10 msg・1 srv。状態型2、独立物理観測型7（LegStateは左右共用）、操作結果型1、明示操作サービス1。既存ワイヤ状態・操作元・共通結果コードを変更しない。明示操作番号はROS内部の新規列挙値。ローカル引渡し、MCUの受理応答、状態成立を分離した。初期トピック名、サービス名とローカル受付/終端状態は今回の実装判断。[設計](../design/pi-ros-interfaces.md)を参照。

## 検証環境

Balancing VM Ubuntu 24.04.4 x86_64。/opt/ros、colconなし。sudo非対話不可のため、OS設定とシステムパッケージに変更なし。公式ROSIDL Jazzyブランチを一時ディレクトリに取得した（ros2/rosidl commit 74d03fe78bcd275d05813bd11477b5e152ab61c7）。rosidl_adapter.parserのparse_message_file / parse_service_fileで全11定義を解析、11/11 PASS。これは実際のROSIDL構文パーサーの試験であり、C++/Pythonの生成やリンク、ROS通信試験ではない。

tests/test_pi_ros_interfaces.py は標準Pythonだけでパッケージメタデータ、生成対象ファイル、各メッセージのフィールド、既存C++列挙値との一致を検査。4/4 PASS。ルートCTestと通常ホスト試験に登録。

| 試験 | 結果 |
|---|---|
| ROSIDL Jazzy公式パーサー | PASS 11/11 |
| 型契約の静的試験 | PASS 4/4 |
| CTest全体 | PASS 90/90（job ec5bf0a428624e4c） |
| 通常・UBSan全回帰 | PASS（job df140fb410c248f8、CubeIDE設定25/25、CAN監査19/19） |
| 仕様整合・Doxygen・差分検査 | PASS（13仕様、7 TODO、129 Markdown、586 API参照、msg/srv掲載ページ確認） |
| colcon / rosidlコード生成 / C++・Python import | NOT_RUN |
| ROS 2 / Zenoh / vcan / 実機 | NOT_RUN |

管理者メール・ライセンスのメタデータは既存balancing_can同様の暫定値。Root CMakeでホストのPython3を必須にした（既存ホスト試験もPythonを利用）。今後はROS環境の整備とCANノードの接続、操作許可・期限の実装、状態/応答の発行、twist_mux、UI・rosbag2、結合試験。追加のCAN ID、診断拡張、実機用閾値の確定は行っていない。
