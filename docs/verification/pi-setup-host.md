# Pi ROS 2環境構築スクリプトの検証（2026-12-07）

対象：BOARD-PI-001、Issue #110、PR #113統合後 master 03749ea。VM Ubuntu 24.04.4 amd64。初回検証時はROS・colcon未導入、sudo -n trueは終了1。ユーザーが通常ユーザーで --build を実行し、導入完了。実機CAN設定・起動は行っていない。

## 実施結果

- 公式ros-apt-source GitHub release 1.3.0のnoble assetを取得し、公開SHA256 f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296と一致、dpkg-debでパッケージ名・版・アーキテクチャを確認。
- 公式debの署名鍵付きAPT設定を一時ディレクトリに展開し、ホストのAPT設定とキャッシュから隔離したapt-get updateでamd64/arm64の署名付きインデックス取得に成功。ROS関連指定19パッケージがそれぞれ存在（jobs 7fed62f7165c4090、bdf7609e48884b80）。直接HTTPSでpackages.ros.orgへアクセスした試行は証明書のホスト名不一致だったが、公式debのHTTP APT設定と署名検証では成功した。署名検証・TLS検証を無効化していない。
- bash -n、--help、--plan、--check（未導入を報告して終了1）、tests/test_pi_setup.py 2/2 PASS。疑似sudo/apt/curl等でplan/checkが変更処理を呼ばず、sudo失敗後にAPT処理を開始しないことを確認。

| 検証項目 | 結果 |
|---|---|
| APT source配布物のSHA256・内容 | PASS |
| ROS関連パッケージ存在 | amd64 19/19、arm64 19/19 |
| 非破壊モード・引数・sudo拒否 | PASS 2/2 |
| CTest全体 | PASS 91/91（job d3ee379d84ea4b25） |
| 通常・UBSan回帰 | PASS（job 8309a5a14c6c4450） |
| 仕様整合・Doxygen・差分検査 | PASS（13仕様、7 TODO、131 Markdown、586 API参照、文書リンク確認） |
| 実インストール、colcon、生成型import | PASS（ユーザー実行、VM側再確認） |
| ROS通信・Zenoh・vcan・実機 | NOT_RUN |

VMの既存Ubuntu索引と取得したROS amd64索引を隔離設定で結合し、apt-get -s --no-remove installによる全指定パッケージの依存解決に成功した。amd64 VMで実インストールも完了した。arm64の全依存解決やPi実機での導入成功は未検証。FlaskはUI実装の初期候補として選択。OS基準はUbuntu noble、LiDAR/Nav2は対象外。ROS/CAN起動なし。詳細は[環境構築手順](../development/pi-ros-setup.md)。

## 実インストール確認（2026-12-07）

ユーザー実行ログに colcon build と生成Python型のimportの成功を確認。VM上で --check を再実行し終了0。colconログ build_2026-12-07_14-41-58 の balancing_can / balancing_interfaces の JobEnded はともに rc=0、生成C++ヘッダー78ファイルを確認。実導入バージョンは ROS base 0.11.0、rmw_zenoh_cpp 0.2.13、ros2_socketcan 1.4.0、twist_mux 4.5.0、rosbag2/MCAP 0.26.11。実通信試験はまだ行っていない。
