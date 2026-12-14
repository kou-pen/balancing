# 実機移行前・最新統合系列の再検証（2026-12-13）

対象コード: `1d9766ae404eee77ec9659983b93cb100d779f22`（PR #220 HEAD）。旧統合版 `cbfc3c914d1eaceff449ba52d9be48754ab6529d` の子孫。旧統合検証の記録は [こちら](prehardware-integration-20261213.md) に保持。今回、master・旧統合worktree・個別PRはマージ・変更しない。レビュー入口: [最新レビュー依頼](../ai/prehardware-review-refresh-20261213.md)。

## 実施済み

- Git祖先検査 exit0（65b5e4536a014880、2706286877e34233 と同一worktreeの履歴確認）。コードの競合解消や新規安全条件変更なし。
- #220の製品/試験コミット `eea831166369939010be55d16eac0309a59ed16a` と対象コードは文書のみの差分。固定runner job 4a0cf77dbc984293 は colcon 4/4、全隔離vcan、Web正常終了9件、Tracebackなし、最終 VCAN integration PASS / exit0 / target.sha一致。実機CANは開いていない。詳細: [Pi起動・操作](../development/pi-monitor-launch.md)。
- 最新コードの通常/UBSan CMake・CTest各137/137合格（9458dc49b7f74ca4 / 54923a3d71434fe0）。
- F303 PowerBench job ce6f144dd61b485a exit0、LogicBench job 5b13627c8f5246bd exit0。ARMリンク・ベクタ検査合格。LogicBenchの10msはビルドfixtureのみ。製品の認定値ではない。DO NOT FLASH。

## 再検証ジョブ

| 対象 | ジョブ | 状態 |
|---|---|---|
| 一括ホスト通常/UBSan | 2bf78527798b4609 | exit0、ホスト試験：全件合格（14a8158c08e94d98） |
| 通常CMake | 0870f83213cd4f36 | exit0、CTest137/137 |
| UBSan CMake | ab3275f0fc5f425f | exit0、CTest137/137 |
| F446 CubeIDE Debug/Release/BenchDebug | 1b95cae7eb4c4ba1 | exit0、全3構成ARMリンク・モード排他検査合格 |
| F303 Debug/Release | ee1fc37214d04642 | exit0、両構成ARMリンク・ベクタ検査合格 |

実機・物理CAN・書込み・通電、独立2物理バス・実ブラウザ・arm64、実機値採用・独立レビューは未実施。ベンチ用操作入力源と独立許可の結線・通信契約は未確定。実機運転許可ではない。
