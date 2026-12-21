# F303 実機書き込み手順（2026-12-21）

今後のF303書き込みは ooedo-vm-mcp の host=balancing を使用する。既定の vm は別ホスト。書き込み対象・給電条件・FW構成を確認し、実機書き込み承認を得る。

作業ディレクトリ: `/home/dev-admin/chatgpt-workspace/balancing-power-bench`。

1. `STM32_Programmer_CLI -l stlink` でプローブを列挙。
2. `STM32_Programmer_CLI -c port=SWD sn=002000373335511635383531` で対象を確認（今回の STLINK-V3MINIE、Device ID 0x422、128 KB、3.27 V）。別プローブの場合は実際のSNを確認する。
3. USB単体・主電力切離し条件のLogicBench: `python3 tools/build_f303_project.py --configuration LogicBench --logic-tx-deadline-ms 5`。5 msは試験用設定。能動出力禁止。
4. `STM32_Programmer_CLI -c port=SWD sn=002000373335511635383531 -w build/f303-cube-project/LogicBench/balancing_f303_logic_bench_DO_NOT_FLASH.elf -v -rst`。DO_NOT_FLASH名は無承認書き込み防止の目印であり、対象・条件・承認を確認して使用する。
5. 終了コード0、Download verified successfully、Software reset is performed を確認。実行時試験は別判定。

2026-12-21 実績: build job request 991f18871ae54d11、flash request ce7479d1c77b413f、30.79 KB、verify/reset成功。抵抗・DCDC未接続。U7のHigh入力試験、ADC実測、実行時CANは未検証。

今後も同じMCPホスト・CubeProgrammer経路を優先し、FW構成とELFパスは試験目的に合わせて確認する。

## U7 USB単体試験

主電源（LiPo）を物理的に切り離し、DCDC・負荷を接続しない。専用FWは出力要求を発生させるため、主電源接続時は使用しない。

- ソースは `tools/f303_u7_bench/u7_bench.c`。ビルドは `python3 tools/f303_u7_bench/build.py`。
- ELFは `build/f303-u7-bench/f303_u7_usb_only_DO_NOT_FLASH.elf`。
- 起動時は両出力Low。非常停止の解除→押下→解除を検出した後、3秒待機する。PB5を10秒、5秒休止、PB6を10秒、5秒休止の順で3回繰り返し、終了時は両方Low。途中の非常停止で終了し、再開にはリセットが必要。
- U7出力はGND基準で実測する。ファームウェアも非常停止で出力要求を解除するため、この試験だけではU7の独立した遮断性能を証明できない。
- 2026-12-21 同一ST-LINKへ書き込み、verify/reset成功（request dd0a01bb908d4ecb）。起動後の `bench_stage=0` とタイマー進行をSWD HotPlugで確認。その後、利用者からR11/R12の電圧変化は問題なしとの報告。個別の実測値は未記録。U7単独の非常停止遮断は未検証。2026-12-21 Release通常FWをビルド（job 4331ffbaa20f4a47）し、ST-LINK Under Reset 1 MHzで書き込み・verify・reset成功。SWDでruntimeStarted=1、ADC valid=1、PB5/PB6 Lowを確認。通常設定はCAN開始と能動電源出力を禁止したまま。Release実機で非常停止押下時PB7 Low、解除後High、両時点でPB5/PB6 LowをSWD確認。VBATの46.3 V実測と約46.2 V換算は単一点の概算照合であり、ADCの傾き・オフセット校正値は変更していない。利用者報告でESTOP_OKは解除時2.76 V、押下時0 V付近。R47/R43各1kとR44 10kの分圧による解除時の期待値は約2.75 V。SWD HotPlug 8 MHzでcore ID取得失敗後、Under Reset 1 MHzで再接続成功。LogicBenchを再書き込みしverify/reset成功。1 MHz HotPlugでADC観測valid=1、inputError=0、IMON/VBAT/DRIVEの生値はいずれも0、runtimeStarted=1を確認。観測時刻は進行。電圧印加時の換算精度は未検証。続いて利用者がVBAT実測46.3 Vと報告。SWD再読取はVBAT 3018、VDDA 3.3 V・分圧比19で約46.2 V。DRIVE_BUS/IMONは0、PB5/PB6/PB7はLow。単一点での概算一致のみ確認。能動出力操作は未実施。

