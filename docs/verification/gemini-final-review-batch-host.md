# Geminiレビュー残件一括修正：F303設定・Pi記録・線形モデル

Issue #154。基準master 760bcde、未マージの#169 (159f352) を含む。2026-12-09。

| 対応 | 変更 |
|---|---|
| F303-12a | ON時の電圧差上限をプリチャージ閾値とは別のmaxOnVoltageDifferenceVとして追加。0は未設定、既存ON電圧範囲保護を維持 |
| F303-12b | HAL ms時計で1ms未満相当の期限になり得る設定を避けるためCAN TX期限2ms以上 |
| F303-12c | PowerController/PowerMonitorの固定設定妥当性を起動時に照合し、バッテリー電圧範囲とBUS READY成立の可能性も照合 |
| F303-12d | main.cの古いOFF専用コメントを現行の出力許可境界に修正 |
| 過剰20の一部 | 固定設定妥当性は構築時に計算し周期中は結果を参照。運転中の観測・保護検査は維持 |
| PI-7e I/O排他 | Recorderのディスク容量、ログ、Popen、終了確認、信号送出を状態ロックの外へ移動。起動中STOP/closeを受理し、二重起動を防止 |
| PI-7e ログ | spawn失敗時に今回生成した空ログだけ削除 |
| PI-7e 終了 | closeのjoinを10秒に制限し、未完了を例外で通知 |
| 過剰23の一部 | Recorderの先頭underscore除外を正規表現に一元化 |
| 制約16の一部 | DDS購読者未発見だけでは停止要求の候補publishを拒否しない。送達成功・実停止成立とは区別 |
| 線形シミュレーション | x_eqと固定x_refを分離。旧形式はx_eq=x_ref、JSON報告にx_eqを記録 |

## 検証

- 通常CTest 104/104、UBSan構成104/104。#169の能動ブリッジ試験を含む。F303設定不整合、1ms期限拒否、ON電圧差等号/超過、Recorderの容量確認中・spawn中の停止と空ログ削除を追加試験。
- Python数値試験17/17（request f34f5493a11d48c5、システムPythonのNumPy/SciPy、skipなし）。非ゼロx_eqと異なるx_refでopen-loopはx_eqを保持し閉ループ要求は変化。
- F303 ARM Debug/Releaseリンク・割込みベクタ PASS (2dd610ba13b24c48 / e22152a9cc2f47e1)、Release text 28016 B。先行#169の変更も含む。
- colcon 4/4 PASS (090031860ec74a12)。初回はconsumer検査を誤った関数に適用したためコンパイル失敗、operateに限定して修正。
- 隔離vcan 23グループ PASS (e4713f86efcf4175)、ROS単体操作試験追加後28グループ PASS (3fd0b728fefa4e52)、VCAN integration PASS。consumer未発見時ESTOPのSUBMITTED_UNTRACKED、3機器統合、MCAP確定を確認。
- 仕様整合、Doxygen、Git差分検査を実施。

## 判断と残件

ON電圧差上限の実機値は未設定（0）。プリチャージの閾値を流用すると負荷時電圧降下で誤停止する可能性があるため、別設定とした。F303 TX期限2msは最小許容設定であり実機推奨値ではない。Recorderの10秒上限は既存SIGINT/TERM/KILLの時間配分を基にしたソフトウェア上の待機限界。カーネルI/O固着、終了不能な子プロセスや電断に対する記録確定・孤児化防止の完全保証はない。今回の復旧で永久ラッチの全種、16bitワイヤ番号周回、再起動後の応答の完全識別、未割当の診断イベント、6節CAD運動学、移動目標とFWの閉ループ接続、物理CAN有効化を完了したわけではない。F446ソース変更なし、ARM F446再実行なし。実機への書込み・通電・駆動なし。
