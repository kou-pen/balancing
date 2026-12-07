# Pi 手動muxのホスト検証（2026-12-07）

対象：BOARD-PI-001、Issue #110。master 6ca51c8（#116統合）。#117のvcan本試験はユーザー指示で保留、別ブランチで実装した。Ubuntu 24.04 amd64 / ROS 2 Jazzy / rmw_zenoh_cpp 0.2.13 / twist_mux 4.5.0。製品FW・CANノード・ワイヤ契約を変更しない。

## 実行

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base build/pi-ros/log build --base-paths raspberry_pi/src --build-base build/pi-ros/build --install-base build/pi-ros/install --symlink-install
source build/pi-ros/install/setup.bash
python3 tests/test_pi_manual_mux.py
```

既存試験のloopback Zenoh設定を共用。実twist_muxとguardを専用ROS名前空間で起動し、人工指令の入出力を比較。NaN/Infなどの異常ケースは発行直前にstampを作り、期限切れによる誤合格を防ぐ。自律入力を送信して手動途絶時の出力なしを確認。

| 項目 | 結果 |
|---|---|
| colcon 3 packages | PASS（94b40fe88b4d4437） |
| Launch定義の読み込み（--show-args） | PASS |
| 手動入力・stamp保持 | PASS |
| 古い/未来/重複/ゼロstamp、非有限・未対応軸/座標 | PASS |
| 自律入力未登録・フォールバックなし、周期再送なし・新規手動復帰 | PASS |
| 既存ROS受信・操作試験 | PASS |
| CTest | PASS 92/92（50e9b07e88f041aa、#117は別ブランチ） |
| 通常・UBSan全回帰 | PASS（97c9dcf6113b4a99） |
| 仕様整合・Doxygen | PASS（13仕様、7 TODO、137 Markdown、600 API参照、ソース・文書リンク確認） |

最終ROS試験job 9c455135649e479b（mux 2回、既存受信・操作試験を実行）。実CAN/vcan未使用。Launchファイルによる全体起動、別ホスト時計、時刻補正、速度上限、CAN送信、実機は未検証。TwistStamped、base_link、100 ms、50 ms timer・20 ms不連続判定は今回の入力境界の実装判断であり実機閾値ではない。[設計](../design/pi-manual-mux.md)。
