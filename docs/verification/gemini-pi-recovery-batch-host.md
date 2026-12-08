# Geminiレビュー Pi通信・監視復旧一括対応

対象 Issue #154、基準master 48f6bb4。2026-12-09。

| 指摘 | 変更 | 検証境界 |
|---|---|---|
| PI-1 / 制約14の一部 | 時計不連続時の手動stamp高水位リセットと鮮度期限1回分の候補抑止 | 通常ROS/mux/vcan回帰。実ROS時計逆行注入は未実施 |
| PI-2 | 製品Launchの拡張CAN v1受信ID完全一致とCAN error mask | 隔離vcanで1500fps相当標準C620混載除外、人工Bus-Off受信・失効・復帰 |
| PI-3 | HTTPソケットtimeout 2秒、block_on_close=false、受付停止後にrecorder.closeを優先 | 未完了HTTPヘッダ保持中のLaunch終了、MCAP読取り |
| PI-6 | 応答受信時刻をPeerStateとwall失効境界に使用 | 人工時刻で処理前に到着済みの後続状態を受理、古い境界を拒否 |
| PI-7a | CAN error/他基板ESTOPの年齢をmax(status,response)で評価 | 通常回帰、専用の異なる年齢設定境界試験は未実施 |
| PI-7b/c | 通常監視も起動時use_sim_time拒否、壁時計を挟む単調時計採取、age減算保護 | colcon/ROS/vcan回帰、実OSプリエンプション注入未実施 |
| PI-7dの一部 | 試験入力解放・期限切れの新規ゼロ一回、pagehide release keepalive | 人工時計の一回性、HTTP→mux→vcanゼロ指令 |
| PI-7gの一部 | Lifecycle shuttingdown監視、motion publish例外時失効・状態通知 | Launch終了/停止回帰。publish例外注入未実施 |
| PI-8の一部 | LAN非loopbackからのHost: localhost拒否、無効APIのtoken非返却、無効機能ポーリング停止 | Flaskルート試験。実ブラウザ未実施 |
| 制約17の一部 | Web表示は最後の有限値＋STALE、HTTP応答期限1秒、stream期限1秒 | 人工時計の前後ジャンプ、上流失効、vcan HTTP失効・復帰 |

PI-4（停止優先度）・PI-5（同一us）既存対応を維持。16bit番号の周回、OperationTest再起動照合、LAN認証・TLS・実CAN TX監視、recorderのファイルI/O排他設計、手動送信間隔の調整、WebとCAN期限設定の共通化は残件。壁時計ジャンプ前の任意遅延メッセージを完全に識別できるわけではない。物理CAN送信経路は引き続き無効、時計の実設定変更なし。F303 ADC/DMA復旧は今回未変更。

## 検証結果

- 通常CTest 103/103、UBSan構成103/103 PASS（build d4b109cb83f147e1 / 9633c78f1e38400b）。初回colconはstd::max型不一致で失敗、修正後4/4（c5f109a0bb8c4a26）、最終Python修正後4/4（f7e4975c50ad40a2）。
- 隔離vcan最終PASS（38936bff593e451f、23 PASSグループ、VCAN integration PASS）。3f9047ea77fb44edも21グループPASS。途中はPython構文エラー、解放ゼロ追加後の旧期待値不一致を修正。追加API回帰を含む243953895eb847baでは3機器SIL動作試験後のLaunch SIGINT終了コード非0が一度発生（pending coroutine警告、全子ノード終了）。同じ最終コードで再実行合格、間欠異常の根本原因は未特定。
- Python構文確認PASS。JSのnode --checkは実行許可エラー、実ブラウザ未実行。静的資産配信確認のみ。
- MCUソース差分なし。ARMクロスビルド再実行なし。実Pi/物理バス/機体への接続・書込み・駆動なし。

実機や本番LANに対する動作保証を意味しない。
