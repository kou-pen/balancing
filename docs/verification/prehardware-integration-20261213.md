# 実機移行前の統合検証（2026-12-13）

master 5cd4c158f931e7b5c06dbd976d7129f9d7722d3d を基準とし、専用 integration/prehardware-20261213 へ関連14PRをローカル結合した。個別PRのマージ承認・実機駆動認定ではない。試験対象 d071cd51c2944dadaf9fd85de2aab89ec95fb29d。

| PR | 統合対象head |
|---|---|
| #185 | d2ee9869f51460946bb1da6780a2d594219cd1b3 |
| #186 | 2ddb2f20ff4853dc2850c6e06851492fe5554e44 |
| #183 | 15afbf851b99cd73018a076a80633ec1293a6f4b |
| #190 | fb0962a03e6f2628a5c5676fd8a1838edc8806c0 |
| #191 | a2d3a7b8f6c34be3060a32fa1305d79ed21edc17 |
| #192 | d4ce3da9b89f69252ce80c25561e2ab3f85e4637 |
| #193 | 139a9f0725237342124256a4693a5821d75f2cc0 |
| #198 | fa0e4cf24eca0dfee2ecf720182914ae51114606 |
| #199 | b1bc9794280660871ee4c5dca6256193be707beb |
| #200 | 68400282fceeb333e4d4edc8ecc002da7492dda3 |
| #201 | 1ef96e15d0ee26a3e24599818da2ff92c8716fa3 |
| #202 | 1f6cae160e2188481e00b4cd657b180c64c79aec |
| #203 | 3413bc4983bbe367bd61877531bf85e96facb9b2 |
| #204 | 690e3e74b29799f9497eec0fa1d09515e2af7c89 |

競合：IMUテストfixtureの両経路、CMakeと一括試験登録の全項目、検証文書の両変更を保持。末尾競合マーカー4行を初回diff checkで発見し、削除後に再configure。新しい制御仕様・安全閾値は追加していない。空間シミュレーション関連PRは今回の統合対象外。

## 検証結果

- 通常CMake build job b80fe9c5f6ab4054 exit0、CTest 124/124（01ad9325814344ab）。
- UBSan build job 114a8e0a6d5e42c3 exit0、CTest 124/124（c60059a7b35a45b8）。
- F446 CubeIDE Debug/Release/BenchDebug、全App翻訳単位・ARM ELF・モード排他境界、全構成PASS（eb3f0d2f3a3e4d6f exit0、c78f9750368845e7）。
- 仕様整合（14c84df81b3648b1）、diff check（41e6e2d3379f411b）PASS。
- 一括ホスト試験 job a6298db4ab6d46d7 exit0、最終「ホスト試験：全件合格」（840c7451ca2b4862 / ce71c4ccee3540bb）。
- 隔離vcan専用コマンド job 4b93d69650bd488d はexit0/VCAN integration PASS。ただし実際のラッパーとsystemd serviceはbalancing-bench-operation固定（f77090b9783f4ad9）。この結果は統合版のvcan合格に数えない。統合worktreeでROS環境をsourceしてcolconを起動するコマンドはMCPに拒否されたため、統合版colcon・隔離vcanは未実施。既存ランナー、許可コマンド、ネットワーク、実機CANは変更しない。

## 再開条件

通常FWの非ゼロ駆動生成境界・独立機構安全判定、実測校正/上限、6軸同時非ゼロ試運転の安全設計・承認、実機WCET/停止、統合版ROS2/vcan、独立レビューは未完。実機通電・書込み・駆動、masterへのマージなし。個別PRはレビュー用に維持。統合ブランチを次の検証基準として利用できるが実機採用版ではない。

## 追加検証（2026-12-13）

コード不変の文書追加後HEAD 5b1e6e528ccb1d2b06f1ef8f61eb6ac79d5686ab で実行。F303 `python3 tools/build_f303_project.py` job 88bbd2f7a55942b8 exit0（103588a99b83425b、5a5e5d8980194790）。Debug/Release両ARM ELF・割込みベクタ・GPIO OFF境界の検査PASS。size Debug text/data/bss=31468/40/5536 B、Release=29500/40/5536 B。DO_NOT_FLASH、実機書込み禁止。Doxygen job 82bd403d6b9a4eb4 exit0（既存日本語言語警告のみ）。Piの登録済みbalancing-pi-buildも既存balancing-bench-operation固定（baffda7f63034d2b）。統合版colcon/vcanは引き続き未検証。専用コマンドや既存worktreeを書換えない。独立レビュー入口は[統合版レビュー依頼](../ai/prehardware-review-20261213.md)。
