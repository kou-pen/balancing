# Pi Web手動入力の非駆動試験

対象：BOARD-PI-001（PI-02、PI-04）、Issue #110。Webの入力・解放・途絶を検証する前段。実機速度指令ではなく、正規化値[-1,1]を表示する試験であり、通常の入力試験は物理単位への変換・ROS publish・CAN送信を行わない。別の明示的な隔離結合試験では、人工倍率でROSへ一度だけ発行する。

| ファイル | 内容 |
|---|---|
| [manual_input_test.py](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/manual_input_test.py) | 単一試験セッション、連番、期限、入力検査 |
| [monitor.py](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/monitor.py) | 明示試験フラグ・HTTP API |
| [monitor.js](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/static/monitor.js) | 入力スライダー、押下・解放、画面離脱処理 |

通常は無効。--enable-input-testを指定したローカルWebのみで試験パネルを表示する。既存Host/Origin/token制限を適用。開く・更新・解放はPOST、状態はGET /api/input-test。複数のセッションを同時に開かず、失効後の旧セッション・重複/逆順番号・範囲外・非有限値・不正型を拒否する。単調時計による最終受付から250msで状態を失効させる（取得・更新時に判定）。新しいセッションでは過去の値を引き継がない。入力済みセッションの解放・期限切れ時は試験用の新規ゼロを一回だけ用意し、100ms以内のpublishで渡す。ページ離脱のreleaseはkeepaliveを使用する。物理停止の保証ではない。期限は試験値であり機体保護値ではない。

ブラウザは正規化した前後/旋回の2軸を指定し、押下中のみ順次サンプルを送る。解放・pointercancel・フォーカス喪失・非表示・通信失敗時はローカル値を中立に戻し、セッション解放を試みる。通信断で解放が届かなければサーバー側の期限で失効する。HTTP応答の遅延・ブラウザタイマー停止・複数端末での実操作は未検証。自動再開しない。実機用の物理速度変換・運転条件は未確定。人工結合試験ではHTTP受理時刻を保持し、最新の未発行サンプルを100 ms未満の場合だけ一度渡す。解放・失効時は保留入力を破棄する。

## 実機手動入力中のARM

F446は、期限内の新規の中立入力が継続していることをARMの受付条件にする。ARMボタンと確認画面の操作中は入力を送れないため、実機手動入力が有効な画面では次の順でARMする。

1. ARMを押し、確認画面で承認する（この時点では送信しない）。
2. 10秒以内に手動入力ボタンを押し続ける。待機中は軸を操作しても中立だけを送る。
3. 中立入力が1秒続けて受理された後、押下を続けている間にARMを一度だけ送信する。

送信前にボタンを離す、通信が途切れる、別の操作を選ぶ、画面を離れる、または10秒を過ぎると取り消す。自動再送はしない。10秒と1秒は画面操作用の値で、機体保護値ではない。F446の `neutral_hold_us` が1秒より長い設定ではARMが拒否されるため、実機設定の確定時に見直す。ARM可否の最終判定はF446が行う。送信後にボタンを離してもARMは取り消されない。停止にはDISARMまたは非常停止を使う。

検証は `python3 tests/test_pi_web_arm_hold_browser.py`（Firefox headless、人工HTTP応答。ROS・CAN・F446の判定は含まない）。CTestには登録していない。

<pre class="mermaid">
flowchart LR
    B["ブラウザ入力試験"] --> H["HTTP受付"]
    H --> C["ManualInputTest / 正規化値"]
    C -->|"有効値または未取得"| B
    C -.->|"明示隔離試験のみ"| X["cmd_vel_manual / mux / guard / CAN候補"]
</pre>

[従来の検証記録](../verification/pi-web-input-test-host.md)・[隔離全経路結合試験](../verification/pi-full-operation-host.md)。実速度入力を有効にする前に、ブラウザ実試験と発行元・生成時刻・入力上限・運転条件を別途確認する。
