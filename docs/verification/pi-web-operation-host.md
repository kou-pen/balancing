# Pi Web明示操作のホスト検証（2026-12-07）

対象：BOARD-PI-001、Issue #110。master 3111512（#120統合済み）。Ubuntu 24.04 amd64 / ROS 2 Jazzy / Zenoh。#117のvcan試験は保留。試験用操作サービスと人工フレームのみ使用する。

| 項目 | 結果 |
|---|---|
| colcon 4 packages | PASS（30a69f1d14a34c2a） |
| 通常起動で操作無効・HTTP制限・C++側拒否 | PASS |
| HTTP受付・CAN候補・番号照合・実状態との分離 | PASS |
| 停止による取消し・照合なしESTOP・応答期限・自動再送なし | PASS |
| 既存ROS/Web/記録/mux回帰 | PASS（Web操作再試験含む8ef9bade87dd4a15） |
| CTest | PASS 94/94（b01bf43de9754159） |
| 通常・UBSan全回帰 | PASS（160fd66b2fd74f4d） |
| 仕様整合・Doxygen | PASS（13仕様、7 TODO、143 Markdown、600 API参照、Webファイル・検証文書リンク） |

tests/test_pi_web_operation.pyは独立loopback Zenoh routerと専用名前空間で、C++試験ノード、通常Web、試験Web、人工CANクライアントを起動する。HTTP POSTから人工CAN候補を確認し、人工応答による終端結果と状態失効を観測する。通常Webがサービス発見可能でも操作を拒否すること、異なるOrigin/不正token/不正値の拒否、停止による旧ARMの取消し、ESTOPの照合なし受付、CLEAR FAULTの期限切れを確認。候補は実CANに接続しない。初回job c336fc5401c444f1。

未検証：ブラウザの実描画/JS実行、全7操作のWeb経由個別試験（7種のC++試験は既存）、Webサービス自体の応答途絶、再起動・番号再利用、負荷/複数端末競合、外部アクセス制御、実CAN送信・実機。Web受付250ms、サービス/終端各2秒、20msタイマー、履歴32件・未解決8件は人工試験の初期実装判断。UIはC++の最終判定を代替せず、物理停止を保証しない。

## 再現

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base build/pi-ros/log build --base-paths raspberry_pi/src --build-base build/pi-ros/build --install-base build/pi-ros/install --symlink-install
source build/pi-ros/install/setup.bash
python3 tests/test_pi_web_operation.py
```

[設計](../design/pi-web-operation.md)。

## Gemini PI-4対応（2026-12-08、Issue #154）

基準master 89d9e54。未送信ESTOPが後続のDISARM/OFFで取り消される欠陥を、ROSを模擬した受付順試験で再現（3件中2件FAIL、request 85fa51db73ee4fdf）。停止要求は非停止の未送信項目のみを取消し、ESTOPを優先して引き渡す。Web側は試験パネル有効・token取得済みなら他のHTTP処理中も停止ボタンを使用できる。複数HTTP処理数を管理し、非停止の進行中拒否を維持する。送信済み要求の取消しは従来のC++側責務。サービス未接続、キュー/履歴上限、期限による受付拒否は維持し、実CAN送信・物理停止を保証しない。

追加単体3/3 PASS、CTest 103/103 PASS、colcon 4/4 PASS（job a3beeb2b19374d1c）、隔離vcan終了0・最終VCAN integration PASS（job 8d0243dc1d3a44d3）。Zenoh終了時の既知警告あり。試験をCTestと通常ホスト試験スクリプトに登録。JSの実ブラウザ実行は未検証（VMのnode直接実行は許可されない）。全通常/UBSanスクリプトの再実行、ARM・実機は今回未実施。
