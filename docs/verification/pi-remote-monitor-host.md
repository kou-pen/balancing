# Pi 外部監視HTTP境界の検証（2026-12-07）

対象：BOARD-PI-001、Issue #110。master 8234bd7（#123統合）。Ubuntu 24.04 amd64 / ROS 2 Jazzy。SSHサーバーやネットワーク設定・秘密鍵は変更していない。

| 項目 | 結果 |
|---|---|
| colcon・HTTP境界試験 | PASS 4/4、HTTP境界（2ece17c3a1944c33） |
| 既存Web/ROS/記録/Launch回帰 | PASS（2ece17c3a1944c33） |
| CTest | PASS 96/96（229ecbfc81b144c3） |
| 通常・UBSan全回帰 | PASS（dbd1b88c7cc741ce） |
| 仕様整合・Doxygen | PASS（13仕様、7 TODO、151 Markdown、600 API参照、文書リンク確認） |
| 外部PCから実SSHトンネル・ブラウザ | 未実施 |

tests/test_pi_remote_monitor_api.pyはFlask test_clientで、SSH転送を想定した異なるHostポートとloopbackの接続元、直接外部接続元・偽装Forwarded系ヘッダー・異なるHost/Origin・token欠落の拒否、通常起動の操作/入力試験拒否を検査する。実SSHではなくHTTP境界の試験である。既存SSHクライアント・サーバー実行ファイルの存在は確認したが、認証・転送許可は未検証。ブラウザは以前のFirefox権限制約により未検証。

SSHローカル転送を初期の外部監視方式とすることは今回の設計判断。Webの外部公開・利用者単位の権限管理・実機操作は未実装。[手順と制約](../development/pi-remote-monitor.md)。
