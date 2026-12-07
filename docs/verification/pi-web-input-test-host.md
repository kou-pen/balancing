# Pi Web手動入力のホスト検証（2026-12-07）

対象：BOARD-PI-001、Issue #110。master 3cdf00c（#122統合）。試験入力は正規化値のみで、ROS publisher・実CAN・実機は起動しない。

| 項目 | 結果 |
|---|---|
| 試験キャッシュ単体 | PASS 4/4 |
| Flask API・通常無効・HTTP制限・期限・解放 | PASS（fd4a1cb8ed9f4676） |
| colcon・既存ROS回帰 | PASS 4/4、Launch・Web操作・記録・状態表示・mux（fd4a1cb8ed9f4676） |
| CTest | PASS 96/96（d4937e6bbd574834） |
| 通常・UBSan全回帰 | PASS（3117478f891d4bfe） |
| 仕様整合・Doxygen | PASS（13仕様、7 TODO、149 Markdown、600 API参照、文書リンク確認） |

tests/test_pi_manual_input_test.pyは人工単調時計で単一セッション、旧番号、範囲外、不正型、NaN/Inf、250ms境界、解放後の旧入力拒否を検査する。tests/test_pi_web_input_api.pyはFlask test_clientで通常無効・HTTP制限・実ルート・表示資産の配信を検査する。ブラウザJSの実行・ポインタ操作は未検証。Firefox snap制約は変更しない。正規化値、250ms期限、60ms送信間隔（HTTP完了後）、150ms POST timeoutはUI試験用実装判断。実速度指令・mux接続・機体保護・外部公開は未実装。

[設計](../design/pi-web-input-test.md)。
