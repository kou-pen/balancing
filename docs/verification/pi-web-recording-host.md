# Pi Web rosbag2記録管理の検証（2026-12-07）

対象：BOARD-PI-001、Issue #110。master af8b1de（#119統合）。Ubuntu 24.04 amd64 / ROS 2 Jazzy / Zenoh / rosbag2 MCAP。#117のvcan本試験は保留。実CAN・実機を起動しない。

| 試験 | 結果 |
|---|---|
| colcon 4 packages | PASS（bb4d4d571671443d） |
| 記録管理単体 | PASS 4/4（不正入力、容量不足、起動異常、稼働中容量不足） |
| HTTP制限・ROS graph動的取得 | PASS |
| 選択記録・実MCAP生成・保存データ読戻し | PASS |
| 全公開トピック記録・実MCAP読戻し・既存記録保持 | PASS |
| CTest | PASS 94/94（003db0561ffa4531、#117は別ブランチ） |
| 通常・UBSan全回帰 | PASS（19af6700d3054779） |
| ROS既存試験回帰 | PASS（記録結合再試験含む95c046c5524a4788） |
| 仕様整合・Doxygen | PASS（13仕様、7 TODO、141 Markdown、600 API参照、Webフォルダ・文書リンク確認） |

試験は独立loopback Zenoh、専用ROS名前空間、一時HTTPポート・一時ディレクトリ。人工Stringトピック2種類を発行し、選択記録では一方のみ、全記録では両方のペイロードをrosbag2_pyで読戻す。正常終了・metadata.yaml・MCAPの存在と二重開始拒否を確認。初回job 3927ca1d853f492e。容量不足は人工freeと無害な子プロセスで試験し、実ディスクは埋めない。

ブラウザ実描画・JS実行、実機記録負荷、実ディスク満杯、長時間記録、電断復旧、複数モニター排他は未検証。試験用容量余裕256MiB、キャッシュ16MiB、一覧更新500ms/期限2秒、停止エスカレーション5/8秒は今回の初期実装判断。操作UI・CAN送信は未接続。[設計](../design/pi-web-recording.md)。

## 再現

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base build/pi-ros/log build --base-paths raspberry_pi/src --build-base build/pi-ros/build --install-base build/pi-ros/install --symlink-install
source build/pi-ros/install/setup.bash
python3 tests/test_pi_recorder.py
python3 tests/test_pi_ros_recording.py
```
