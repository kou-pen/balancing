# Balancing — 二輪脚バランシングロボット

STM32F446（メイン制御）、STM32F303（電源管理）、Raspberry Pi（ROS 2 監視・記録・Web UI）の3基板で構成される二輪脚ロボットの制御ソフトウェア群です。左右の六節リンク脚（RobStride RS06 × 4軸）と左右車輪（DJI M3508 + C620 × 2軸）を協調制御し、初期目標（P0）として**固定脚長での倒立・前後走行・旋回・安全停止**を実現します。

3基板とCANバスの接続は [全体構成図](docs/architecture.md) を参照してください。

---

## 1. 人間の開発者が最初に読むガイド（最短経路）

ドキュメント間の移動を最小限にするため、現行コードの解説は以下の文書に集約しています。

| 知りたいこと | 読む文書 | 内容 |
|---|---|---|
| **システム全体と3基板の役割** | [全体アーキテクチャ](docs/architecture.md) | F446・F303・Piの責務分離、通常FWと試運転FWの違い、安全境界 |
| **起動〜制御〜送信〜停止の実行順** | [処理順序・シーケンス図](docs/diagrams.md) | `main.c` 起動から 500 Hz / 1 kHz 周期、CAN送受信、停止までの呼び出し順 |
| **制御理論・数式とコードの対応** | [制御理論と実装の対応](docs/software-core.md) | 姿勢推定・六節リンク運動学・LQR・VMC・PD/PIの数式と実装関数・変数名 |
| **フォルダ構造と全ファイルの役割** | [フォルダ別コード案内](docs/design/public-api.md) | 全ソースファイルの担当処理と「どこから呼ばれ、何を呼ぶか」の一覧 |
| **基板別の詳細設計** | [F446](docs/design/f446-firmware.md) ／ [F303](docs/design/f303-firmware.md) ／ [Pi](docs/design/pi-software.md) | 各基板の内部モジュール設計・ビルド構成・起動モードの一冊ガイド |
| **全ドキュメントの案内図** | [docs/ 総合索引](docs/index.md) | 設計ガイド・要求仕様・立ち上げ手順・検証記録・AI文書の分離マップ |

---

## 2. 3基板とオフラインツールの役割分担

| ディレクトリ | 対象 | 主な役割 |
|---|---|---|
| `firmware/f446/balancing_f446/` | **STM32F446 メイン制御基板** | 500 Hz 状態推定・LQR/VMC制御、RS06（CAN1 250 Hz）・C620（CAN2 500 Hz）通信、運転状態機械（`DISARMED` / `ARMING` / `BALANCING` / `FAULT`） |
| `firmware/f303/balancing_f303/` | **STM32F303 電源基板** | 1 kHz ADC電圧・電流監視、主電源のプリチャージ・出力状態管理、電池・駆動バス電圧と主経路電流の監視、物理非常停止の独立遮断とCAN停止処理 |
| `raspberry_pi/src/` | **Raspberry Pi (ROS 2 Jazzy)** | Zenoh peer通信、CAN2テレメトリ受信、Flask Webモニター、rosbag2（MCAP）記録、スコープ付き明示操作・モータ試運転監視 |
| `tools/` | **オフラインPCツール群** | 実機CANログからの校正候補算出、CAD物理モデルと離散LQR設計Webシミュレータ、ビルド・仕様整合・ホスト試験ランナー |

---

## 3. 通常運転用ファームウェアと試運転用ファームウェアの区別

本リポジトリでは、実機立ち上げ時の誤駆動を防ぐため、**通常運転用ビルド**と**試運転（ベンチ）用ビルド**をコンパイル時に完全分離しています（実行時切り替えはありません）。

| 基板 | ビルド構成 | 用途と動作範囲 |
|---|---|---|
| **F446** | `Debug` / `Release`（通常FW） | 500 Hz 状態推定・制御パイプライン一式。既定設定（`productionRuntimeConfig{}`）は空で非駆動。認定済み設定時のみ停止出力または実機駆動経路を結合 |
| **F446** | `BenchDebug`（試運転FW） | `BALANCING_BENCH_BUILD` 定義。通常 `Application` をリンクせず、単軸 `MotorBench` または 6軸 `SixAxisBench` のみ起動（上限 0.5 Nm/A・200 ms、毎周期外部 `permit` と健全IWDG必須） |
| **F303** | `Debug` / `Release`（通常FW） | 1 kHz 電源監視・プリチャージ制御一式。既定設定（`productionConfig{}`）は空で電源ON・CAN送信・IWDGすべて無効 |
| **F303** | `LogicBench` / `PowerBench` | `LogicBench`: 物理電源出力とIWDGを `static_assert` で封鎖しCAN通信・ADC読取のみ確認。`PowerBench`: 固定設定が成立した場合にのみ、明示CAN ON要求で単体電源試験。既定設定では電源出力不可 |

---

## 4. ビルド・検証・APIドキュメント生成

```sh
# 1. 仕様ID・Markdownリンク・CANプロトコル契約の検査
python3 tools/validate_specs.py
python3 tools/check_can_contract.py

# 2. オフラインHTMLドキュメント（Doxygen + Mermaid図 + 実フォルダナビ）の生成
doxygen Doxyfile

# 3. ホスト単体試験・SIL結合試験（通常ビルド + UBSan）の一括実行
python3 tools/run_host_tests.py
```

Doxygenの出力先は `build/docs/html/index.html` です（左ツリーから `firmware/f446/`・`firmware/f303/`・`raspberry_pi/`・`docs/` の全フォルダとソースコードを辿れます）。

---

## 5. 仕様正本・検証アーカイブ・開発規約（役割別の分離）

- **要求仕様・通信仕様の正本**: [仕様ID索引](docs/spec-index.md) ／ [CAN ID総覧](docs/can-id-table.md) ／ [開発ロードマップ・TODO](docs/todo/roadmap.md)
- **環境構築・実機校正・PR運用**: [開発・PR手順](CONTRIBUTING.md) ／ [CubeIDE C++設定](docs/design/cubeide-cpp.md) ／ [Pi ROS 2構築](docs/development/pi-ros-setup.md) ／ [実機設定・校正計画](docs/development/physical-calibration-plan.md)
- **過去の試験証拠アーカイブ**: [検証記録一覧](docs/verification/index.md)（ホスト試験PASSは実機の物理安全性を保証しません）
- **AIエージェント専用規約**: [AGENTS.md](AGENTS.md) ／ [AI文書ルータ](docs/ai/context.md)（人間向け設計解説とは分離しています）
