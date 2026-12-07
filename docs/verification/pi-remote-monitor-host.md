# Pi LAN直接監視の検証（2026-12-07）

対象：BOARD-PI-001、Issue #110。master 8234bd7（#123統合）。ユーザー指示によりSSH転送必須方式を撤回し、LAN直接接続を採用。Ubuntu 24.04 amd64 / ROS 2 Jazzy。ネットワーク設定・SSH設定は変更していない。

| 項目 | 結果 |
|---|---|
| colcon・LAN HTTP受付試験 | PASS 4/4、API（7ce6ba40efdc4e02） |
| 既存Web/ROS/記録/Launch回帰 | PASS（7ce6ba40efdc4e02） |
| CTest・通常/UBSan全回帰 | 変更前PASS（96/96、229ecbfc81b144c3、dbd1b88c7cc741ce）。今回の差分はPython Web/Launchと文書・試験のみ |
| 仕様整合・Doxygen | PASS（13仕様、7 TODO、151 Markdown、600 API参照） |
| VM内の非loopback IPv4実HTTP | PASS（人工状態、操作無効） |
| 外部PCからの実接続・ブラウザ | 未実施 |

tests/test_pi_remote_monitor_api.pyはFlask test_clientでLANからの状態取得・記録受付と既存Origin/token検査、ローカル限定の試験操作との分離を検査する。既存Launch結合試験はループバックを明示し、実機を起動しない。信頼できるLANで認証なしHTTPを使用する。外部PCからの到達性、実ブラウザ、実機通信は未検証。

[接続手順](../development/pi-remote-monitor.md)。
