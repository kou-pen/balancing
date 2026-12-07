# Pi Web状態モニターの検証（2026-12-07）

対象：BOARD-PI-001、Issue #110。master 9eb0538（#118統合）。#117の隔離vcan本試験はユーザー指示で保留。Ubuntu 24.04 amd64、ROS 2 Jazzy、rmw_zenoh_cpp、Python/Flaskを使用。実CAN、操作・速度ノード、実機は起動しない。

## 試験

- tests/test_pi_web_state.py：人工wall/steady時計による未取得・独立観測、状態期限、ROS通信途絶、上流fresh=false、旧/未来stamp、不正値、時刻補正の境界検査。
- tests/test_pi_web_monitor.py：独立loopback Zenoh router、固有ROS名前空間、HTTPの一時loopbackポートを使用。人工ROS報告10種類を実際のrclpy購読へ送り、HTTP JSONと配信資産を検査する。

| 項目 | 結果 |
|---|---|
| colcon 4 packages | PASS（d81c8d2420174cb9） |
| 表示キャッシュ単体 | PASS 5/5 |
| HTTPページ・JS/CSS配信・POST拒否 | PASS |
| 全10トピックの値・未取得 | PASS |
| 上流失効・新規報告による復帰・発行途絶 | PASS |
| cmd_vel/to_can_busのpublisherなし | PASS |
| 既存ROS受信・操作・mux回帰 | PASS（Web結合再試験含む bb0f924990e94556） |
| CTest | PASS 93/93（a63a15f7de3d4712、#117は別ブランチ） |
| 通常・UBSan全回帰 | PASS（f9fdbb7563a4444f） |
| 仕様整合・Doxygen | PASS（13仕様、7 TODO、139 Markdown、600 API参照、Webフォルダ・文書リンク確認） |

初回HTTP結合試験job 1568b0b3aff544b4。ブラウザの実レンダリング・JavaScriptの実行・外部端末・実機データ・記録管理は未検証。読み取り専用・loopback限定であり公開用サーバーの認証・負荷試験を行っていない。表示期限500/250ms、ブラウザ100ms取得周期、8080ポートは今回の開発用実装判断。[設計](../design/pi-web-monitor.md)。

## 再現

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base build/pi-ros/log build --base-paths raspberry_pi/src --build-base build/pi-ros/build --install-base build/pi-ros/install --symlink-install
source build/pi-ros/install/setup.bash
python3 tests/test_pi_web_state.py
python3 tests/test_pi_web_monitor.py
```
