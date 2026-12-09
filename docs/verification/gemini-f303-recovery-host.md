# Geminiレビュー F303 ADC/DMA復旧と制御周期の競合対策

対象 Issue #154、基準master 760bcde。

## 変更

- 制約4: ADC/DMA異常では従来通り即時両EN Low、観測を失効。異常をApplicationのFAULTへ渡し、起動意図を破棄する。旧能動状態のCAN通知を取消す。FAULT/OFF出力の適用確認後にのみADC/DMA復旧を試みる。
- ADC1/DMA1 Channel1 IRQだけ停止、DSB/ISB、HAL_ADC_Stop_DMA、DMAチャネル停止・旧フラグ消去、HAL_DMA_Init、ADC状態とエラー消去、NVIC保留消去、6半語DMA開始の順。SysTick等は有効のまま。HALがDMA開始失敗を返さない場合もDMA BUSY/ENを照合する。通常起動にも同じ照合を追加。失敗時はADC/DMA IRQを抑止し、100ms間隔で再試行する。成功時は旧観測無効のままIRQを許可し、新規取得が必要。FAULT解除や電源ONは復旧自体では行わない。
- 制約8の一部: 能動GPIO適用前後にFIFOを採取し、通常の受信だけで拒否しない。捕捉済み停止は直ちに両EN Low、次周期用にも保持。読み切れないFIFOは保守的に拒否する。単一の次周期通知/UIFでは即FAULTにせず、2件以上滞留では遮断を維持。CAN送信・IWDG更新は引き続き厳格な周期完了確認が必要。
- 構造的ブロッカー5の一部: startF303Runtimeに起動時設定を渡し、実製品Cブリッジとホスト試験で同じ起動入口を使用。既定productionConfigは空。GPIO出力許可は起動時のみ確定し、既存の停止ラッチは保持する。

## 検証

通常CTest 104/104、UBSan構成104/104合格。追加の能動ブリッジ試験で人工CAN ON、GPIO書込み中の通常CAN受信と単一UIF、ADCエラー即OFF、復旧失敗・再試行、復旧後の自動再投入なし、新規明示ON、書込み中のESTOPを検査。既定構成試験で起動順・旧DMA/ADC/NVICフラグの消去、HAL停止/初期化/開始失敗およびHAL成功でもDMA未開始の拒否を確認。既存ホストスクリプトにも能動試験を登録したが、今回はCMake/CTest経路で実行。

ARM Debug/Releaseリンク・割込みベクタ合格（job 7c2f7ae4bf154bef / c5e9d3b7652944cd）。Release text 27800 B、data 32 B、bss 2512 B。起動入口の分離に伴い旧文字列依存のメタデータ検査で一時失敗したため、新しい入口と空の製品設定を確認する検査へ更新した。

## 残件・判断

100msは再試行負荷制限の暫定ソフトウェア値。実ADC/DMA復旧時間、IRQ競合、HAL停止失敗時の実周辺状態、IWDG期限と最悪実行時間、回路の物理遮断、ADC校正・実機設定は未検証。読み切れないFIFOと実際の複数周期滞留は引き続き拒否する。GPIO出力ラッチ確認は物理MOSFET遮断の証明ではない。Pi/F446ソース変更なし、今回colcon/vcan再実行なし。実機書込み・通電・駆動なし。
