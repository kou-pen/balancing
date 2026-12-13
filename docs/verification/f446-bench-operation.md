# F446 単軸試運転の明示操作接続

基準 master 26c03a5、実装 863f985、試験 67f5869。T-F446-11/12、BEHAV-001、BOARD-F446-001。App新規ファイル0（98ファイル、46 C++、旧C0）。

## 2026-12-10 追加検証：型付き操作入口

基準master `653934d`。既存のホスト用操作コールバックを `BenchOperation` と `BenchOperationResult` に置換。生成Cと同じ `balancing_f446_bench_service` をホスト試験から使用する。開始・停止・出力は一周期の引数であり、保留・再送しない。呼出側は新規開始イベントを一度だけ渡す責任を持つ。停止を優先し、開始を拒否する周期欠落時でも停止を処理する。停止結果は停止要求の処理を示し、TX完了・物理停止とは区別する。FAULT解除・上限・時間・CAN wireは変更しない。

- 通常CTest 109/109（build `fe00968f1b3e4c53`、test `3c21a5bc2c67435e`）。
- UBSan CMake構成 CTest 109/109（build `b32728a1e1414e81`、test `a1d8ba4c00434b1d`）。全件の終了コード0。
- F446 Debug/Release/BenchDebug ARM clean-build・モード分離 PASS（`5fa2034d9b694f32`）。単軸開始処理はBenchDebugのみ許容、通常FWでは禁止。既定boardConfigと生成mainの操作なし入力は維持。
- F446模擬HALでRS06/C620のC ABI経由開始・停止、同時要求、欠落時停止、重複時FAULT、停止後の自動再始動なし、起動前拒否を確認。
- Pi製品コードおよびF303の変更なし。今回のcolcon/vcan・F303 ARM・一括run_host_tests.pyの再実行は行わない。実機入力源（Web/USB等）、出力定数、実機書込み・通電・回転は未接続または未検証。

以下は従来のコールバック版の検証履歴。

## 実装

MotorBench.hpp/.cppのpollに既定nullptrの操作関数を追加。旧送信終端・CAN受信・既存保護判定・停止確認の後、次の送信予約前に一度呼ぶ。C620の停止中ゼロ更新と新規操作の競合を回避する。f446_motor_bench_runtime.cppのserviceCanBenchで番号・時計を検査して操作を通す。欠落1回でも新規操作を通さず、既存6ms故障契約は変更しない。操作元はホスト試験のみ。開始と停止の同時操作は停止優先、拒否は再試行しない。既存requestPulse/cancelを利用する。

起動固定のモータID・出力上限・時間、0.5Nm/A・200ms、150ms、4/2ms、CAN wire、既存故障・停止・IWDG処理を変更しない。C ABIは操作なし固定、既定boardConfigは無効。物理入力・実機パラメータを設定しない。

## 検証

- CTest 79/79（7b3d400e155d4501）。既存76回帰＋RS06、C620、周期異常の操作接続3件。
- 起動前、停止未確認、未完了TX、NaN・上限超過を拒否。RS06 Type4送達後のReset確認、Type3送達後の新規Running確認、短時間出力と停止。C620は選択チャネルだけの模擬出力。停止優先、旧終端待ち、自動再始動なし、時間満了、欠落番号・重複番号、バス異常/RX欠落、非選択バス無送信を確認。従来の単体試験で鮮度・送達期限・有効化期限を検証。
- 実機操作、通電、物理停止、出力の安全認定、WCET/スタックは未実施。実機操作経路は未接続。

通常・UBSan全体回帰（85e7effb59704c68）PASS。ARM管理cleanBuild（af72b0fac18e4ebc）Debug/Release/BenchDebug各46 App翻訳単位、0 error/0 warning。nmでserviceCanBenchはBenchDebugのみ。全ELFに`MotorBench::requestPulse`、consumeOperation、旧DriveCycle、initializeDriveSil、`MotorFramePlan::compose` なし。Debug text226988/data2828/bss13352 B、Release text79020/data2828/bss13352 B（#94と同じ）、BenchDebug text83964/data2748/bss14336 B（text+152 B、RAM不変）。仕様530参照、CAN監査19/19、CubeIDE設定24/24、Doxygen全98ソースリンク、diff check合格。

## 単軸IWDG更新失敗の同周期整合（2026-12-13）

BOARD-F446-001 / BEHAV-001。#221を基準に、単軸ランタイムで認定済み・結合済みIWDG更新の失敗が駆動状態に反映されず、開始要求の成功応答・非ゼロパルス継続が残る不具合を人工HALで再現した。RS06開始、C620開始、C620パルス中の3条件とも修正前はFAULTのassertで失敗（c4c77669346a4bbc）。

`serviceCanBench` は既存の完了証跡で認定済み更新に失敗した場合、`MotorBench::fault()` へ接続し、旧駆動取消要求とFAULT保持を行う。周期終了時の状態がRS06のEnablingまたはC620のPulsingでない場合、開始を成功扱いしない。既存の単軸・6軸上限、許可・時間・CAN ID、通常運転、IWDG開始設定は変更しない。未結合watchdogでの人工試験は従来通り。物理入力接続・独立停止・実機用IWDG採用は未認定のまま。

初回修正後、3ケースで取消要求のassertが失敗（2acffc79d06841a8）。既存fixtureはservice復帰時にのみTXRQに対応するTMEを落としていたため、同一周期内のIWDG更新時に人工CANメールボックス占有を反映するhookを追加した。製品側の取消条件は緩和しない。修正後、開始応答拒否、FAULT保持、旧非ゼロ取消要求、停止/ゼロの新規送信、IWDG更新再試行なし、復帰後の開始拒否を確認。対象19/19（c82b5e0a5a804044）。CMake・一括ホスト試験に3ケースを登録した。停止要求と物理停止は別である。

実機操作入力の結線は引き続き別作業。生成mainにはUSB HS Host初期化があるがUSB FS初期化本体は空、USART2/UART4はピンAF設定のみ。現行のCAN2通常運転契約もベンチ操作用ではない。新規通信ID/USBクラス/ピン割当・独立許可条件を推測で確定しない。単軸RS06では現行CAN1だけを起動するため、PiからCAN2で操作する構成には受信専用CAN2の所有権も検討が必要。単軸/6軸のC ABIを既存mainの無操作設定から実機入力に変更しない。実機書込み・通電・駆動なし。

対象 `db4826e` の通常CMake build job `98bc414dd80540b0` exit0、CTest 140/140（fbb3a808e19c4174）、UBSan build job `91c33320923e4e37` exit0、CTest 140/140（ec3bd5578b7b483d）、仕様整合・diff check合格。F446 ARM job `c447d7c005dc4176` 終了0、全3構成・モード排他合格。 一括ホスト試験は新ケース登録のみで再実行なし。Pi製品コード・CAN契約変更なしのため今回のcolcon/vcanは再実行していない。

## C620単軸試運転での既存CAN2非常停止（2026-12-13）

BOARD-F446-001、BEHAV-001、PROTO-PWR-001。#222を基準に、CAN2を選択した単軸試運転でも既存F303/PiのEMERGENCY_STOP（0x0004BC01 / 0x0004FC01、拡張ID、DLC0）を受けてFAULTを保持する。修正前は両送信元とも人工HAL試験でFAULTへ遷移せず失敗（05d859b3ea6f4610）。

C620用フィルタは選択モータ報告1枠に既存非常停止2枠のみを追加。IDE/RTRと全29bit IDを照合し、DLCは既存CanRouterで照合する。通常ARM、速度、設定、その他の操作を受信・配送しない。MotorBenchのCANイベント回収中に既存stop(true)を呼び、同周期の明示開始より優先する。旧非ゼロを取消要求し、終端回収後に共通0x200ゼロへ移行し、開始の再要求でFAULTを解除しない。既存6軸・RS06単軸のフィルタとバス所有権、上限、時間、通常FW、CAN wireは不変。RS06単軸はCAN1のみ起動するため今回のCAN2非常停止は届かない。独立物理遮断は必須であり、CAN停止は代替ではない。

新規2ケースで既存2送信元の不正DLC拒否、正常DLC0と同周期開始の競合、FAULT・取消要求・停止ゼロ・再始動拒否、フィルタのIDE/RTR・ID・通常ARM排除、非選択CAN1未起動を検証。対象ランタイム21/21（998e87acc3fc4d00）。CMakeと一括ホスト試験へ登録。操作開始通信・実機の独立許可は未接続。実機操作・物理CAN・通電・書込みなし。

対象 `796496a` の通常CMake build job `b9211c70db4c44ce` exit0、CTest 142/142（8e1ca4809c3941de）、UBSan build job `9f7e86bde463489e` exit0、CTest 142/142（a095b08e7d614fa8）、F446 ARM job `3102c6f737c34027` 終了0、全3構成・モード排他合格。 仕様整合・diff check合格。一括ホストは新規2ケース登録のみで全体再実行なし。Pi製品コード・CAN wire変更なしのため今回のcolcon/vcan再実行なし。

## RS06単軸試運転の明示CAN2停止受信（2026-12-13）

BOARD-F446-001、BEHAV-001、PROTO-PWR-001。#223を基準に、RS06単軸の固定設定 `MotorBenchConfig::rs06Can2StopReceiver` を追加。既定false、未認定設定は従来通り起動拒否。C620構成にtrueを指定すると拒否する。認定済みRS06構成で明示trueの場合に限りCAN1モータ通信に加えてCAN2の停止受信を起動する。CAN1専用試験は維持する。

CAN2の全14フィルタを明示設定し、既存F303/Pi EMERGENCY_STOPの2つの拡張IDのみ許可、IDE/RTR照合とRouterのDLC0照合を維持。CAN2にモータ指令や操作応答の送信経路、通常ARM/速度入力を設けない。CAN2は通常CANモード（ACK等を行うため物理listen-onlyとは異なる）、TX mailbox empty通知を追加しない。CAN1と停止専用CAN2のCanPortは別インスタンスで、不要時は第2ポートを構築しない。両ポートを構築後に通知を開始し、片側失敗時は通知解除・所有者破棄・起動済み両バス停止。停止失敗時は既存rollbackFailedラッチに従う。

既存の有限回数イベント回収にCAN2を含め、非常停止とRxLost/Bus-offを既存FAULT・旧指令取消へ接続する。Bus-off復帰でもFAULT解除なし。無通信・正常受信は外部許可や独立物理遮断の健全性を証明しない。既存IWDG・上限・時間・CAN wireは変更しない。外部試運転開始入力・独立許可の結線は未確定。生成mainの無操作と未認定boardConfigを維持し、実機への書込み・通電・駆動は行わない。

新規5ケースでPi/F303のDLC0停止、DLC不正除外、同周期開始拒否、CAN2 Bus-off/RxLost、旧CAN1駆動取消とType4、FAULT保持、CAN2データ送信なし、フィルタの正確性と通常操作排除、片側フィルタ/開始/通知失敗からのrollback、従来構成と排他を検証。対象26/26（2cf4a9d58dea4189）。CMake・一括ホストスクリプトに登録。物理CANの接続・終端・通信遅延・安全停止時間は未測定。

対象 `4e67ba1` の通常CMake build job `d7cdb1def3604600` exit0、CTest 147/147（7f0ced71b4fb4e33）、UBSan build job `6f90757e8e7c4ea4` exit0、CTest 147/147（e3594f97219b477e）、F446 ARM job `3cb554d3944f41ac` 終了0、全3構成・モード排他合格。 仕様整合・diff check合格。一括ホスト試験は新規5ケース登録のみで再実行なし。Pi製品コード・CAN wire変更なしのため今回のcolcon/vcan再実行なし。

## 単軸の独立外部許可とIWDG開始条件（2026-12-14）

BOARD-F446-001、BEHAV-001。#225を基準に単軸のC ABI・C++ランタイム入口へ毎周期の `permit` を追加し、生成mainと生成同期スクリプトを同時変更した。生成mainはfalse、開始なしのまま。既存APIを別経路で迂回できるようにはしない。MotorBenchの内部単体試験APIは従来通り。

6軸側の既存条件に合わせ、現在周期の独立許可、実IWDG開始、デバッグ停止設定なし、更新失敗なし、認定済み更新ポートと過去1回以上の正常完了、連続周期・健全な時刻を新規開始に要求。許可は保存しない。外部許可・IWDG条件・周期開始条件を失った有効化/駆動中の軸はCAN回収前にFAULTに移行し、旧駆動取消と停止処理を継続する。停止同時要求は停止応答を優先するがFAULTは解除しない。許可復帰でも再始動しない。1周期欠落時の既存6ms契約は維持。6軸と同じ6ms未満の周期完了条件を単軸にも適用する。過時間そのものの追加人工注入試験と実機WCET測定は未実施。

新規5ケース：RS06有効化中（停止同時要求）、RS06駆動中、C620駆動中の許可喪失、IWDG未起動、デバッグIWDG停止設定。初周期・許可なしの開始拒否、既存非ゼロ取消要求、停止、FAULT保持、許可復帰後の開始拒否を検査。既存駆動試験は人工HALの認定IWDGを起動して新しい入口を通す。対象ランタイム31/31（9a54600a019e4621）。実機のIWDG値、許可入力元の配線・極性・鮮度、独立物理遮断、実機開始通信は未認定。通常運転、CAN ID、出力上限・パルス時間は変更なし。実機書込み・通電・駆動なし。

対象 `5909c44` の通常CMake job `f576f2c641da4140` exit0、CTest 152/152（d83459508d614523）、UBSan job `8b851eb3580b4c47` exit0、CTest 152/152（ec0cbb8a655543d4）、F446 ARM job `ba6b32da9f8942c6` 終了0、全3構成・モード排他合格。 仕様整合・diff check合格。ホスト一括スクリプトは新規5件登録のみ、Pi製品コード・CAN wire変更なしのため隔離vcan再実行なし。
