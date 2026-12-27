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

## 独立レビュー指摘対応（2026-12-13）

対象レビュー：ユーザー提示の「実機移行前統合版・独立レビュー結果」、対象cbfc3c914d1eaceff449ba52d9be48754ab6529d。実装不備2件に対応。レビューは読み取り専用であり、実機認定ではない。

| 指摘 | 修正 |
|---|---|
| 1 High / CTRL-LQR-001 | physical_candidate.deriveの未分類片脚質量を実際の入力リンク6質量・車輪質量から算出。片脚総質量内の再配分で、部品質量を二重加算しない |
| 2 Low / PROTO-C620-001 | assemble_runtime_calibrationの半周境界を元の校正器と同じDecimal十進演算へ変更。RPM×us >= 30000000を拒否 |

修正前に追加回帰試験が失敗（10b194f883c94d0b、質量1.25278 vs 1.15278kg、917us境界直下の誤拒否）。人工例はwheel_mass=.54、leg1=.13、leg6=.09、leg_assembly=2.11223、cad_mass=10.53425で、修正後total_mass=14.18535kg（旧式14.38535kg）。元のtest_physical_candidateに部品質量更新で総質量が増える期待値があったため、総量を別途更新する契約に修正。負の未分類質量を拒否し、既定質量・物理モデルの再計算を維持。

半周条件は15000us/2000RPMのちょうど境界、直下、917us/32715.376226826607RPM（旧式誤拒否）、1457us/20590.25394646534RPM（旧式誤受理、d9524ad9d7674ac0）等を検証。人工校正レポートの統合境界の試験であり、速度上限を実機認定しない。

検証：設定統合8/8（b49183bd8e704ffe）、物理候補7/7（715a223e44b24ea7）、物理感度1/1（0d68e3a7854d4404）、車輪校正8/8（92df611759dc4eb9）、CMake build e3de55b6652843cc exit0、CTest124/124（00d808c46e0c4679）、仕様整合（72b54ded8a6943cb）PASS。変更はPython設計/校正ツール・試験・文書のみ。新枝のUBSan全体、一括ホストスクリプト、ARMクロスビルド、統合版Pi colcon/vcanは未再実施。製品FW・閾値・実機駆動許可は不変。通常非ゼロ生成境界・独立機構安全・6軸同時非ゼロ試運転の別承認事項は保留。実機書込み・通電・物理CAN・masterマージなし。独立再レビュー未実施。

### レビュー修正後の追加結合検証

人工測定値で修正後の物理モデルから算出したLQR候補（質量14.18535kg）を、実際のF446 BalanceControl.cpp の balance_math::computeLqr へ渡す回帰試験を追加。未認定ゲインの拒否・ゼロ出力を確認した後、ホスト内の人工fixtureに限定して数値演算を実行する。平衡点、6状態の正負単独変化、複合変化と位置偏差クリップの計15条件について左右合計車輪/股関節トルク計30値をNumPyの行列積と比較（絶対誤差2e-5 Nm未満、C++側の浮動小数点積和融合なし、UBSan有効）。実際の機構・制御安定性・ゲイン認定ではない。製品構成のverifiedを変更しない。

設定統合試験9/9（62d6bbab1f0648e4）、通常CTest124/124（6da6cdfcfff8444b）、UBSan CMake build job 65dc80dd08984d2c exit0、UBSan CTest124/124（3b147ee0d1d34950）。一括ホスト再試験 job 0daa48e1e4854b59 は終了コード0（全件合格、状態確認 51fdeae25c0d463b）。ARM再ビルド・統合Pi colcon/vcan・独立再レビュー・実機検証は未実施。製品FW、実機駆動許可、制御仕様・安全閾値は不変。
