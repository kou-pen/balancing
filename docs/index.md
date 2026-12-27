# ドキュメント総合案内 (`docs/`)

本リポジトリのドキュメントは、**①人間向けの現行設計ガイド**、**②変更管理された要求仕様・TODO**、**③開発環境・実機試験手順**、**④過去の検証記録・AI専用文書** の4層に分離しています。

現行プログラムの仕組みやデバッグ箇所を調べる際は、**第1節の設計ガイドだけ**を読めば全体を追える構成になっています。

---

## 1. 人間向け：現行ソフトウェア設計・実装ガイド

実際のソースコードと1対1で対応する解説です。過去の開発経緯やPR履歴は含めず、**現在の実装**のみを説明しています。

| 読む順番 | 文書 | わかること |
|---:|---|---|
| **1** | [全体アーキテクチャ](architecture.md) | ロボット全体の構成、3基板（F446・F303・Pi）の役割分担、通常運転FWと試運転FWの区別、安全設計の全体像 |
| **2** | [起動〜制御〜送信〜停止の処理順序](diagrams.md) | `main.c` の起動から割り込み、500 Hz / 1 kHz 周期ループ、バランシング演算、CAN送信調停、停止・FAULT復帰までのシーケンス図 |
| **3** | [制御理論・数式と実装の対応](software-core.md) | 座標系、IMU姿勢フィルタ、六節リンク運動学・ヤコビアン、車輪オドメトリ、6状態LQR・脚長/Roll PD・Yaw PI・VMC・モータ換算の数式と対応 `.cpp` 関数 |
| **4** | [フォルダ別コード案内（全ファイル一覧）](design/public-api.md) | `firmware/f446/`・`firmware/f303/`・`raspberry_pi/src/`・`tools/` のフォルダ階層、全ファイルの担当処理、呼び出し元・呼び出し先 |
| **5-A** | [F446 ファームウェア設計](design/f446-firmware.md) | F446のデータ所有権、観測スナップショット、CAN送信スケジューラ、操作入力切替、試運転FW（`MotorBench` / `SixAxisBench`）の統合解説 |
| **5-B** | [F303 電源基板ファームウェア設計](design/f303-firmware.md) | F303の1 kHz監視パイプライン、割り込み優先度と排他、プリチャージの内部3段階と外部状態、GPIO前後照合、3つのビルド構成（通常 / `LogicBench` / `PowerBench`） |
| **5-C** | [Raspberry Pi ソフトウェア設計](design/pi-software.md) | ROS 2 4パッケージ構成、Zenoh peer通信、CAN受信・要求照合、`monitor.launch.py` の6つの用途、Webモニター・MCAP記録・スコープ付き操作・ベンチ監視 |

### 個別トピック別の詳細設計・オフライン検討資料 (`docs/design/`)

- **F446 内部詳細**: [データ所有権](design/data-model.md) ／ [観測スナップショット](design/observation-snapshot.md) ／ [CAN送信スケジューラ](design/can-scheduler.md) ／ [モータ層・試運転](design/motor-layer.md) ／ [操作入力切替](design/operator-input.md) ／ [CubeIDE C++構成](design/cubeide-cpp.md)
- **制御要素別の補足**: [姿勢フィルタ](design/attitude-filter.md) ／ [脚運動学](design/leg-kinematics.md) ／ [固定脚長PD・Roll PD](design/leg-pd-roll.md) ／ [Yaw PI配分](design/yaw-pi.md)
- **Raspberry Pi 個別要素**: [ROS 2型定義](design/pi-ros-interfaces.md) ／ [CAN受信ノード](design/pi-ros-receive.md) ／ [操作受付](design/pi-ros-operation.md) ／ [手動twist_mux](design/pi-manual-mux.md) ／ [Webモニター](design/pi-web-monitor.md) ／ [rosbag2記録](design/pi-web-recording.md) ／ [Web明示操作](design/pi-web-operation.md) ／ [Web手動速度入力](design/pi-web-input-test.md)
- **オフライン設計シミュレータ・CAD物理台帳**: [物理モデル・LQR設計Web](research/simulation-web.md) ／ [ゲインスケジュール検討](research/gain-scheduling-web.md) ／ [リアルタイム非線形倒立Web](research/realtime-balance-web.md) ／ [離散線形シミュレータ](research/linear-simulation.md) ／ [六節リンク統合・感度検討](research/sixbar-integration-candidate.md) ／ [演算軽量化・LUT検討](research/f446-computation-optimization.md) ／ [物理パラメータ収集票](research/physical-parameter-survey.md) ／ [CADアセンブリ質量台帳](research/cad-assembly-masses-20261210.md) ／ [ABS脚リンク質量・慣性台帳](research/abs-leg-mass-properties-20261210.md) ／ [過去の物理パラメータ調査](research/historical-physical-parameters.md)
- **3Dシミュレータ（未認定）**: [3D LIVE ARENA](design/spatial-live-arena.md) ／ [3D動力学・路面走行Web](design/spatial-balance-web.md)

---

## 2. 要求仕様・通信プロトコル・開発計画（規範的正本）

要求仕様（`docs/specs/`）は固定の**仕様ID**を持ち、実装コードのDoxygenコメント（`@spec{...}`）と紐づいています。

| 分類 | 入口・ファイル | 内容 |
|---|---|---|
| **仕様ID索引** | [spec-index.md](spec-index.md) | 全13仕様IDの登録簿と設計決定（MOTOR番号）の対応 |
| **通信ID早見表** | [can-id-table.md](can-id-table.md) | CAN1（RS06）・CAN2（C620＋自作v1 35メッセージ）のID・単位・結果コード総覧 |
| **基板仕様** | [F446制御基板](specs/boards/f446_control.md) ／ [F303電源基板](specs/boards/f303_power.md) ／ [Raspberry Pi](specs/boards/pi.md) | 各基板のハードウェア境界、周期、安全要件 |
| **制御・動作仕様** | [ロボット動作](specs/behavior/robot_operation.md) ／ [倒立・VMC](specs/control/balance_vmc.md) ／ [状態推定](specs/control/state_estimation.md) ／ [ジャンプ（P2後続）](specs/behavior/jump.md) | 運転状態遷移、ARM条件、制御則の要求仕様 |
| **通信プロトコル** | [RS06 CAN1](specs/protocols/rs06_can1.md) ／ [C620 CAN2](specs/protocols/c620_can2.md) ／ [電源CAN2](specs/protocols/power_can2.md) ／ [遠隔操作CAN2](specs/protocols/remote_can2.md) ／ [DualSense USB](specs/protocols/ps5_usb.md) ／ [BNO055 I2C](specs/protocols/bno055_i2c.md) | 各フレームのビット・バイト配置と物理単位の正本 |
| **開発計画・TODO** | [開発ロードマップ](todo/roadmap.md) ／ [制御](todo/control.md) ／ [F446](todo/f446.md) ／ [F303](todo/f303.md) ／ [通信](todo/protocols.md) ／ [実機検証ゲート](todo/verification.md) ／ [ジャンプ](todo/jump.md) | P0〜P2の到達条件、未検証項目、実機立ち上げゲート（G0〜G4） |

---

## 3. 開発環境・実機ベンチ・校正手順 (`docs/development/`)

| 分類 | 文書 | 内容 |
|---|---|---|
| **開発環境・Git運用** | [エディタ・clangd・Ruff](development/editor.md) ／ [Git構成](development/git.md) ／ [GitHub運用規約](development/github-governance.md) ／ [GitHub初期設定](development/github-setup.md) | モノレポ開発環境、コミット分離・PR上限ルール |
| **Raspberry Pi 運用** | [Pi ROS 2環境構築](development/pi-ros-setup.md) ／ [監視・操作Launch起動](development/pi-monitor-launch.md) ／ [LANブラウザ接続](development/pi-remote-monitor.md) ／ [隔離vcan結合試験](development/pi-vcan-test.md) | Ubuntu 24.04 + Jazzy環境構築、監視・隔離試験の起動手順、自動回帰試験 |
| **実機ベンチ・校正** | [実機設定・校正計画](development/physical-calibration-plan.md) ／ [機体組立前の単体・6軸ベンチ](development/preassembly-bench.md) ／ [F303ロジック・単体電源ベンチ](development/f303-logic-bench.md) ／ [モータベンチWeb監視](development/motor-bench-monitor.md) ／ [24 V独立ベンチ手順記録](development/24v-independent-bench-20261212.md) | 無負荷ロジック確認→単軸/6軸ログ収集→オフライン校正ツール4本→設定投入までの段階的手順 |

---

## 4. 検証記録アーカイブとAI専用文書（設計解説から分離）

- **`docs/verification/`（検証証拠アーカイブ）**: 過去に実行したホスト単体試験・SIL・クロスビルド・vcan試験のコミット付き記録です。通常のコード理解で通読する必要はありません。一覧は [検証記録索引](verification/index.md) を参照してください。
- **`docs/ai/` および `AGENTS.md`（AI開発管理専用）**: AIエージェント向けの作業ルータ（[context.md](ai/context.md)）および第三者レビュー引継ぎ記録（[review-handoff.md](ai/review-handoff.md) 等）です。
- **`docs/assets/`**: Doxygenのフォルダナビゲーション定義（`folder-navigation.dox`、`doxygen-layout.xml`）とオフラインMermaid描画資産です。
