# Pi 状態鮮度・要求照合（ホスト検証、2026-12-07）

対象：BOARD-PI-001、PROTO-PWR-001、PROTO-REMOTE-001。Issue #110。

#111 を master 56aaac4 に統合した。Balancing VMのトンネルが切断され、RDCも全端末offline、SentinelXにも稼働ホストがなかった。GitHub上で実装・試験コード・文書の候補を分離コミットした。2026-12-07にBalancing VMへの接続が復旧し、PR #112の実装候補 d8155a3 を取得。通常・UBSan単体、CTest全体89/89（job 62485c5363854765）、仕様整合、Doxygenを実行して合格した。ROS 2試験は未実施。今回の差分はSTM32製品コード・CAN契約を変更しない。

## 処理の範囲

- PeerState.hpp / PeerState.cpp：F303 POWER_STATUSとF446 ROBOT_STATUSの最後の復号済み観測を別々に保持する。状態報告の受信時刻と期限で有効性を判定する。失効時も旧値は残すがfresh=false。受理応答だけでは状態を更新しない。
- 時刻はローカル単調時計のus。期限の等号、未来時刻、同一ストリームの逆順・同時刻報告は拒否。受信欠落と時計逆行では状態の鮮度・待ち要求を失効し、欠落以前の遅延報告を拒否する。snapshotは読み出し専用であり、時計逆行のラッチは更新APIが行う。
- 電源系・運転系の引渡し済み要求を宛先ごとに一件保持し、番号・種別・応答元・時刻・期限の一致時のみ一度返す。停止要求はその宛先の待ち要求を破棄し、Pi起点ESTOPは両方破棄する。応答元の検査はCanPeerの固定ID検査を前提とする。他機器のESTOP受信時などにinvalidateを呼ぶ責務は将来のROSノードにある。
- 期限は構成値であり既定0は未設定。今回の試験期限は人工値。実機の期限値は未確定。
- 実装判断：同一PeerState内で16bit要求番号の再利用・周回を許さず、引渡し済み番号は登録失敗時も消費する。番号枯渇時は照合を拒否する。停止候補の送信許可とは独立。再起動をまたぐ旧応答識別はCAN v1上保証できないため、再起動境界・番号の運用は未解決。
- trackSubmittedは下位層への引渡しの記録であり、物理送信完了・安全許可のAPIではない。呼出側は非停止要求の重複・滞留・番号再利用を送信前に防ぐこと。登録失敗で停止送信を妨げないこと。送信失敗通知、ROS接続、UI操作、電源/運転状態による操作可否判定は未接続。追加診断や運動指令送信の実装は含まない。

## 試験

tests/test_pi_peer_state.cpp を作成し、ルートCMakeとtools/run_host_tests.pyに登録。次の項目を検証した。期限値は人工設定であり、実機値ではない。

| 試験 | 結果 |
|---|---|
| 未設定期限、状態の独立更新、期限等号、未来・逆順報告 | PASS（通常・UBSan単体） |
| 要求番号・種別・宛先・受信時刻の照合、重複・期限超過 | PASS（通常・UBSan単体） |
| 受理応答と状態報告の分離、欠落・時刻逆行 | PASS（通常・UBSan単体） |
| OFF/DISARM/ESTOPによる待ちの取消し、番号再利用・周回、時刻上限 | PASS（通常・UBSan単体） |
| CTest全体 | PASS 89/89 |
| 通常・UBSan全回帰 | PASS（job 9f4f038012ac49ac、CubeIDE設定25/25、CAN監査19/19） |
| 仕様整合・Doxygen・差分検査 | PASS（13仕様、7 TODO、127 Markdown、586 API参照） |
| ROS 2 / Zenoh / vcan / 実機 | NOT_RUN |

Doxygenは既知の日本語翻訳警告のみ。PeerState.hpp/.cppのソースリンクとフォルダページの生成を確認した。ROS 2はVMに未導入のためament/colcon、Zenoh、vcan、実機通信は未検証。

前回の88/88合格は#111時点の証拠であり、今回の変更後の合格ではない。

## Gemini PI-5対応（2026-12-08、Issue #154）

基準 master 1181837、ソース ef4492d、回帰試験 5f3e845。停止要求前のinvalidateと新規要求の登録が同じusに起きた場合、従来のrecentは同時刻を拒否し照合待ち自体を登録できなかった。ローカルの呼出順が確定している新規引渡しを、外部受信時刻の不確実な観測とは分離した。失効は既存pendingを消去し、同時刻以後の登録は新番号だけ、応答は引渡し・失効より厳密に後、逆行・期限到達・重複番号は従来どおり拒否する。実送信許可、CAN仕様、安全設定の変更なし。

追加回帰は修正前にPowerOff同時刻登録でFAIL（LastTest.log 1524行）、修正後CTest 102/102 PASS。対象UBSanは独立CMake設定（CMAKE_CXX_FLAGS=-fsanitize=undefined -fno-sanitize-recover=all、リンクに-fsanitize=undefined）でpeer_state_tests 1/1 PASS。全通常/UBSanスクリプトはjob cb0e58847cef4e50でF446既存統合試験のUBSanコンパイルが30秒期限に達し中断（テストのFAILではない）。全スクリプト完走とは扱わない。colcon 4/4 PASS（job 2868629f98174a1b）、隔離vcan終了0、最終VCAN integration PASS（job 0ead3de094bb479c）。終了処理時のZenoh session closed警告あり。実機未実施。
