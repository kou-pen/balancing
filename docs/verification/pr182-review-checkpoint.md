# PR #182 レビュー前の再検証（2026-12-11）

Balancing VM、`/home/dev-admin/chatgpt-workspace/balancing-bench-operation`、コード対象 `955f7ba5ab1a0037f79325dddfc79ecbbeef5a0d`、比較基準 `6a4dd59f0f37dec6fd3db9df29260c6e605caa5a`。対象のソース・試験を変更せず、レビュー入口・索引・本証拠を追記する。PR #182 は未マージ。このチェックポイント時点では独立レビューは未実施。後続の[Gemini指摘対応と再検証](pr182-gemini-followup.md)を参照。[レビュー依頼](../ai/pr182-review.md)と併用する。

| 今回の実行 | 結果 | 証拠 |
|---|---|---|
| CMake通常ビルド、CTest | 110/110 PASS | job befc572ea3e949e9、request 410534f9681746db |
| CMake UBSanビルド、CTest | 110/110 PASS | job 782c0391ef194f4d、request 8aed3c728baf4d05 |
| python3 tools/run_host_tests.py | 通常/UBSan 全件合格、終了0 | job 178c939df6254996 |
| python3 -m unittest discover -s tests -p 'test_*candidate.py' -v | 13/13 PASS | job 20b565ed06704168 |
| 追加モデル検証（下記12コマンド） | 全12コマンド終了0 | job 32d6c92785e84882、PASS REVIEW MODEL SUITE 12 |
| make -C firmware/f446/balancing_f446/Release -j4 all | 終了0、既存生成物の増分ビルド確認 | job 298a9071cc4f4c44 |
| git diff --check origin/master...HEAD | PASS | 対象SHAで確認 |

Release ELF text=95036 B、data=628 B、bss=20176 B。前回製品コード変更時の再生成結果と一致。今回クリーン再ビルドではない。独立DWT計測ELFは下記コマンドで再リンクしたが、基板書込みやサイクル計測はしていない。通常のテスト後に直接ctestを呼ぶ試みはMCPの実行エラーとなったため、既存のcmake --build --target test経路で再実行し上記の合格を確認した。

## 追加モデル検証コマンド

```sh
python3 -m unittest discover -s tests -p test_linear_sim.py -v
python3 -m unittest discover -s tests -p test_gain_schedule.py -v
python3 -m unittest discover -s tests -p test_physical_robustness.py -v
python3 -m unittest discover -s tests -p test_fixed_gain_sensitivity.py -v
python3 -m unittest discover -s tests -p test_tune_fixed_gain.py -v
python3 tools/build_sixbar_bench.py
python3 tools/build_sixbar_bench.py --ubsan
python3 tools/build_sixbar_integration_bench.py --ubsan
python3 tools/build_f446_math_timing_probe.py
python3 tools/run_sixbar_closed_loop.py
python3 tools/run_sixbar_closed_loop.py --cycle --ubsan
python3 tools/run_sixbar_closed_loop.py --tuned-motion --ubsan
```

選定Q/Rによる6走行条件は速度追従・倒立・人工軸制限・故障停止の試験条件を満たす。停止補正のPython比較は回帰2/2（上記13件に含む）。数学候補の評価であり、実機安全条件の認定ではない。従来固定ゲインの6不安定条件と2秒走行追従不合格は意図した比較結果として残す。

## 未実施・未認定

F446 Debug/BenchDebug、F303 ARM、Pi colcon/隔離vcanは今回の再実行対象外（本PRでF303/Pi製品ソース変更なし）。過去の検証記録を参照する。ブラウザ実表示、F446実時間、CAN実配線、I2C、電源・独立停止・支持治具、実軸制限、実機校正、実物の走行・倒立、可変脚長、通常非ゼロ駆動は未検証。独立レビューの指摘修正、測定、実機採用は別途承認。今回の文書変更については仕様整合、Doxygen、差分チェックを実施しPRに最終結果を記す。
