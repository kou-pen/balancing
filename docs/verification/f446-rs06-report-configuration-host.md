# F446 RS06 Type24明示設定・CAN1受信失効境界

Issue #154。基準master 0a17c5b。

## 実装

- Rs06PeriodicReportConfigに検証済み8バイトのONペイロードと4軸一括期限を保持。Byte6=1、検証済み、非ゼロ期限、正当な宛先を要求。未確定バイトを推測しない。既定productionRuntimeConfigは空。
- 通常FWのrequestRs06PeriodicReportsは停止専用構成、非駆動状態、両バス正常、4軸の新鮮なReset確認が必要。自動起動はしない。MotorCanLinkが既存CAN1 Schedulerの背景枠へ1件ずつ投入し、固有トークンの終端を確認して次軸へ進む。4軸期限、通信欠落、条件喪失、TX失敗で中断。取消要求後も旧トークンの終端まで新規要求を拒否する。遅延TXOKで失敗を成功に変えない。Sentは全4件の送信完了のみ。モータの実設定・周期を証明しない。
- MotorServiceはCAN1欠落/Bus-Off/復帰の配送境界以下とBus-Off中の旧RXを採用せず、旧Type2による停止確認再成立を防ぐ。通常FWでは主ループ配送時の時刻を使用する。従来のモータ鮮度期限と通常停止優先は維持。Bench側の別実装は今回未変更。

## ホスト試験

- 通常CTest 105/105、UBSan構成105/105（build 3b25d525625d423a / cee4a8e86684491d）。新規停止専用ランタイム試験 --report をCTestとホストスクリプトに登録。無設定・停止確認前の拒否、明示要求、1軸ずつのワイヤID/全8バイト照合、送信完了のみではType24受信を生成しないこと、期限等号、遅延TXOK、RX欠落取消、同時刻の旧Reset拒否、境界後の再要求を確認。Codec単体でByte6、期限、未検証、宛先を検査。人工ペイロード・20000usは実機仕様でない。
- F446 CubeIDE Debug/Release/BenchDebug clean-build、新規ARM ELFとモード排他検査 PASS (00f8e8ca1fba425d)。仕様整合・Doxygen・Git差分検査 PASS。初回Doxygenは追加引数の説明不足で失敗し、ヘッダコメントを補完して再実行合格。既知の日本語翻訳警告のみ。

## #177統合後の再検証（2026-12-09）

最新master `000d017452b7b0671c4f4093e824cc50a70fe9a9` をPR #175へマージし、競合2ファイル（Rs06Codec.cpp、レビュー対応表）を解消。Geminiの単精度化・既存最適化と履歴を保持した。検証対象 `578736f2d6450746a31ace2297caf2eddcd0c070`。

- 通常CTest 107/107 PASS（build `364cd69309464db6`、test `8ecebd256bbd4f7c`）。
- `tools/run_host_tests.py` は並行ビルド中のC++コンパイル30秒制限に達して中断（`169ebfe4f5a844af`、終了1）。代替の既存UBSan CMake構成（CXX flags: `-fsanitize=undefined -fno-sanitize-recover=all`、linker: `-fsanitize=undefined`）を再ビルドし、CTest 107/107 PASS（build `3df75b9cf6a2495b`、test `9ffb48d955e54b61`、終了0）。一括スクリプト自体の完走は未確認。
- F446 CubeIDE Debug/Release/BenchDebug ARM clean-build・ELF/モード分離 PASS（`1bcfc63ecc00474f`、終了0）。
- Pi colcon全4パッケージ PASS（`d565f510848f405c`）、隔離vcan・Web/ROS/3機器結合 PASS（`fbb31abf89664751`、終了0、`VCAN integration PASS`）。固定runner checkoutで実行し、物理CANには接続していない。
- 仕様715参照・CAN表、Doxygen（既知の日本語翻訳警告のみ）、Git差分検査 PASS。F303 ARMは前回#177の記録を参照（今回ソース変更なし）。

## 境界

実機のType24ペイロード全バイト、報告頻度、4台のFW版・ホストID・送信期限は未確定。操作入力への設定要求導線、実機設定適用確認、周期周波数の自動検査は未実装。実際のCAN調停・取消時間も未測定。今回、報告設定を停止専用構成に限定し、非ゼロ駆動経路を追加しない判断とした。BenchのCAN受信失効境界は別途対応。Pi/F303ソース変更なし、colcon/vcan/F303 ARM未再実施。実機書込み・通電・通信・駆動なし。
