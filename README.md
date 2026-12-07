# Balancing — 二輪脚ロボット

STM32F446で左右の脚（RS06 × 4）と車輪（C620 × 2）を制御し、STM32F303が電源、Raspberry Piが操作・監視・記録を担当します。最初の目標は固定脚長での基本バランシングです。

## プログラムを読む

| 知りたいこと | 文書 |
|---|---|
| ファームウェア全体の構造と現在の動作 | [全体構成](docs/architecture.md) |
| ファイルの配置・クラスの役割・コードへのリンク | [フォルダ別コード案内](docs/design/public-api.md) |
| 起動・割り込み・500 Hz周期の呼び出し順 | [処理順序の図](docs/diagrams.md) |
| どの型・クラスがデータを所有するか | [データ構造](docs/design/data-model.md) |
| 文書全体のフォルダ一覧 | [docs/](docs/index.md) |

## 現在地（2026-12-07）

対象はmaster 2f305b6（#126まで統合）と今回の文書整理。#127はレビュー中であり、masterに含まれません。

| 機器 | 実装済み・ホストで確認した範囲 | 残り |
|---|---|---|
| [F446 メイン制御](docs/architecture.md) | 500 Hz制御、状態推定、CAN・USBの論理処理、SIL | 実機ARM・非ゼロ駆動、物理モデル・ゲイン・上限・周期の確認 |
| [F303 電源基板](docs/specs/boards/f303_power.md) | 電源状態機械、ADC換算、CAN、論理GPIO、F446とのSIL | CubeMX生成（保留）、実GPIO/ADC/HAL接続、電源実測 |
| [Raspberry Pi](docs/specs/boards/pi.md) | ROS 2 Jazzy、Zenoh peer、CAN受信変換、Web監視・記録、試験操作 | 実CAN送信、実速度入力、実機一括起動・結合 |

[実装全体](docs/architecture.md) ・ [検証記録](docs/verification/index.md) ・ [残作業](docs/todo/roadmap.md)。F446通常ビルドは既定で非駆動、停止専用出力も明示設定時のみ。試運転は独立したBenchDebugです。Webの試験操作は実機指令に接続していません。

## 開発環境

[CubeIDEとC++](docs/design/cubeide-cpp.md) ／ [Pi・ROS 2環境構築](docs/development/pi-ros-setup.md) ／ [開発・PR手順](CONTRIBUTING.md) ／ [仕様索引](docs/spec-index.md)。

```sh
python3 tools/validate_specs.py
doxygen Doxyfile
python3 tools/run_host_tests.py
```

Doxygenの出力は `build/docs/html/index.html`。ホスト試験とARMクロスビルドは実機動作・物理安全性を保証しません。AIの規則は [AGENTS.md](AGENTS.md) に分離しています。
