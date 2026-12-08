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

## 現在地（2026-12-08）

対象はmaster 1d773f8（#150まで統合）とF446関節範囲評価のレビュー版。

| 機器 | 実装済み・ホストで確認した範囲 | 残り |
|---|---|---|
| [F446 メイン制御](docs/architecture.md) | 500 Hz制御、状態推定、CAN・USBの論理処理、SIL | 実機ARM・非ゼロ駆動、物理モデル・ゲイン・上限・周期の確認 |
| [F303 電源基板](docs/specs/boards/f303_power.md) | 電源状態機械、ADC/DMA・GPIO・CAN・IWDGのHAL接続、起動統合、F446とのSIL | 実機設定、ADC校正、電源・保護・停止実測 |
| [Raspberry Pi](docs/specs/boards/pi.md) | ROS 2 Jazzy、Zenoh peer、Web・記録・操作・速度の隔離vcan結合、3機器実コードSIL | 実機用設定・物理CAN送信許可・ブラウザ/実Pi検証 |

[実装全体](docs/architecture.md) ・ [検証記録](docs/verification/index.md) ・ [残作業](docs/todo/roadmap.md)。F446通常ビルドは既定で非駆動、停止専用出力も明示設定時のみ。試運転は独立したBenchDebugです。Webの試験操作は実機指令に接続していません。

独立レビューの入口：[Geminiレビュー引継ぎ](docs/ai/review-handoff.md)。実機用設定・校正・通電・書込みの前にレビューする。レビュー未実施であり、実機駆動許可ではありません。

## 開発環境

[CubeIDEとC++](docs/design/cubeide-cpp.md) ／ [Pi・ROS 2環境構築](docs/development/pi-ros-setup.md) ／ [開発・PR手順](CONTRIBUTING.md) ／ [仕様索引](docs/spec-index.md)。

```sh
python3 tools/validate_specs.py
doxygen Doxyfile
python3 tools/run_host_tests.py
```

Doxygenの出力は `build/docs/html/index.html`。ホスト試験とARMクロスビルドは実機動作・物理安全性を保証しません。AIの規則は [AGENTS.md](AGENTS.md) に分離しています。
