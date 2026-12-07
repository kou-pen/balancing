# Pi Web手動入力の非駆動試験

対象：BOARD-PI-001（PI-02、PI-04）、Issue #110。Webの入力・解放・途絶を検証する前段。実機速度指令ではなく、正規化値[-1,1]を表示する試験であり、物理単位への変換・ROS publish・CAN送信を行わない。

| ファイル | 内容 |
|---|---|
| [manual_input_test.py](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/manual_input_test.py) | 単一試験セッション、連番、期限、入力検査 |
| [monitor.py](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/monitor.py) | 明示試験フラグ・HTTP API |
| [monitor.js](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/static/monitor.js) | 入力スライダー、押下・解放、画面離脱処理 |

通常は無効。--enable-input-testを指定したローカルWebのみで試験パネルを表示する。既存Host/Origin/token制限を適用。開く・更新・解放はPOST、状態はGET /api/input-test。複数のセッションを同時に開かず、失効後の旧セッション・重複/逆順番号・範囲外・非有限値・不正型を拒否する。単調時計による最終受付から250msで状態を失効させる（取得・更新時に判定）。新しいセッションでは過去の値を引き継がない。期限は試験値であり機体保護値ではない。

ブラウザは正規化した前後/旋回の2軸を指定し、押下中のみ順次サンプルを送る。解放・pointercancel・フォーカス喪失・非表示・通信失敗時はローカル値を中立に戻し、セッション解放を試みる。通信断で解放が届かなければサーバー側の期限で失効する。HTTP応答の遅延・ブラウザタイマー停止・複数端末での実操作は未検証。自動再開しない。ROS発行時刻の生成や物理速度への変換、運転状態との整合は実装していない。

<pre class="mermaid">
flowchart LR
    B["ブラウザ入力試験"] --> H["HTTP受付"]
    H --> C["ManualInputTest / 正規化値"]
    C -->|"有効値または未取得"| B
    C -.-> X["ROS/CANには接続しない"]
</pre>

[検証記録](../verification/pi-web-input-test-host.md)。実速度入力を有効にする前に、ブラウザ実試験と発行元・生成時刻・入力上限・運転条件を別途確認する。
