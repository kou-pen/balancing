# docs/

2026-12-08、master 1d773f8（#150まで統合）とF446関節範囲評価レビュー版を基準に整理。[独立レビュー引継ぎ](ai/review-handoff.md)

現行コードを調べる入口は、[architecture.md](architecture.md)（全体）→ [design/public-api.md](design/public-api.md)（フォルダ別）→ [diagrams.md](diagrams.md)（処理順序）です。Doxygenでは左側の実フォルダ名から各ソースの宣言・実装へ移動できます。

| フォルダ | 役割 |
|---|---|
| [design/](design/public-api.md) | F446・F303・Piの現行コードの役割・API、数学・通信の設計 |
| [F303電源基板の仕様](specs/boards/f303_power.md) | 承認済み10項目、回路境界、電源状態と復旧 |
| [Raspberry Piの仕様](specs/boards/pi.md) | PI-01〜07、ROS 2・Web UI・記録管理 |
| [specs/](spec-index.md) | 要求仕様の正本。実装済みとは限らない |
| [todo/](todo/roadmap.md) | 未完了の作業・受入条件 |
| [verification/](verification/index.md) | 日付・コミット付きの検証証拠。旧実装の記録も保持 |
| [development/](development/editor.md) | 開発環境・Git・運用 |
| [Pi・ROS 2環境構築](development/pi-ros-setup.md) | Ubuntu 24.04 / Jazzy、依存導入・ビルド |
| [Pi監視・記録の起動](development/pi-monitor-launch.md) | routerなしLaunch、監視・記録 |
| [PiのLAN接続](development/pi-remote-monitor.md) | IPアドレスからWeb UIを開く |
| [物理モデル・LQR設計](design/simulation-web.md) | CAD候補、設計Web、ゲインと検証（PR #182レビュー版） |
| [リアルタイム倒立・走行Web](design/realtime-balance-web.md) | 六節リンク非線形モデル、操作・外力・可視化 |
| [3D LIVE ARENA](design/spatial-live-arena.md) | 実時間自由走行・タイヤ摩擦候補 |
| [3D動力学・路面走行Web](design/spatial-balance-web.md) | 独立6軸・接触反力・坂・不整地・3D再生（未認定） |
| [実機設定・校正](development/physical-calibration-plan.md) | 測定の順序、記録欄、設定先、未認定の境界 |
| [機体完成前の試験準備](development/preassembly-bench.md) | 単軸CANログ、24 V・ロジック試験、物理パラメータ収集 |
| [単軸モータ監視](development/motor-bench-monitor.md) | 選択した1軸の受信値・表示履歴・記録 |
| [F303ロジック単体試験](development/f303-logic-bench.md) | 48 V未接続のCAN・ADC・GPIO試験準備 |
| [ai/](ai/context.md) | AI専用の参照順 |
| `assets/` | DoxygenとMermaidの表示設定 |

| 直下の文書 | 役割 |
|---|---|
| [architecture.md](architecture.md) | 実装の全体像と動作範囲 |
| [diagrams.md](diagrams.md) | 起動・周期・送受信・状態遷移の図 |
| [software-core.md](software-core.md) | HAL非依存の制御数学と状態判定 |
| [can-id-table.md](can-id-table.md) | CANの用途・ID一覧 |
| [spec-index.md](spec-index.md) | 固定仕様IDの索引 |

現行説明と要求仕様と検証記録を混ぜない方針です。細かな引数・戻り値・単位は実コードのDoxygenを正本とします。
