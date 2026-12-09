# Pi Web明示操作（人工フレーム試験用）

対象：BOARD-PI-001（PI-02、PI-05）、Issue #110。Web状態モニター・記録管理（#119、#120統合済み）へ、既存の試験用操作サービスのクライアントを追加する。実機送信・速度指令・運転保護条件は変更しない。

## 構成

<pre class="mermaid">
flowchart LR
    U["Web操作パネル"] -->|"明示POST"| H["Flask / 受付"]
    H --> Q["OperationTest / 期限付きキュー"]
    Q -->|"ROSサービス"| C["C++ 操作受付・PeerState"]
    C --> F["人工CAN候補"]
    C -->|"サービス応答・終端結果"| Q
    Q -->|"HTTP GET / 操作履歴"| U
    C -->|"独立した状態報告"| S["既存状態表示"]
</pre>

| ファイル | 責務 |
|---|---|
| [operation_test.py](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/operation_test.py) | HTTP受付、ROS非同期サービス、要求番号と終端の照合 |
| [monitor.py](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/monitor.py) | 明示試験フラグ、HTTP境界、ROS executorへの接続 |
| [index.html](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/templates/index.html)・[monitor.js](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_web/balancing_web/static/monitor.js) | 試験操作と受付・照合結果の表示 |

通常起動では操作クライアントを生成せず、操作POSTを拒否する。Web側 --enable-operation-test とC++側 enable_operation_test=true を明示した人工フレーム試験に限定する。試験用の専用ROS domain/router/名前空間で使用し、候補を物理CAN送信にremapしない。Web側からCANフレーム・速度指令は生成しない。

## HTTPと操作結果

GET /api/operation は enabled、ready、operations、token を返す。POST /api/operation/submit は operation と source の整数のみを受け付ける。操作番号は既存Operate.srvの7種（POWER ON/OFF、ARM、DISARM、CLEAR FAULT、SELECT SOURCE、ESTOP）。SELECT SOURCEだけUSB/CAN選択値を受け付ける。既存のHost/Origin/token検査を適用し、外部公開しない。202はWebローカル受付であり、送信や成立の保証ではない。

| phase | 意味 |
|---|---|
| queued / calling | Web受付済み / ROSサービス応答待ち |
| submitted | C++のSUBMITTEDと要求番号を取得 |
| completed | 操作番号・要求番号・時刻が一致した終端通知 |
| rejected / untracked | C++側拒否 / 照合不能な引渡し |
| cancelled_local | サービス呼出し前に期限切れ・停止要求等で取消し |
| unknown | 応答または終端の未確認、例外等 |

MATCHED時だけwire_resultが有効。ACCEPTEDも実際のON/BALANCINGを保証しない。実際の状態は既存の状態トピックだけから表示する。

HTTPスレッドはローカル受付のみ、ROS executorの20msタイマーがサービスを一度呼び出す。非停止要求は受付から250ms以上経過した未送信要求を廃棄し、`STOP`/`EMERGENCY_STOP` は250msで失効させない（重複停止時は受付時刻を更新）。サービス応答は2秒、終端待ちはCAN側の response_max_age_ms にROS配送余裕250msを加えた期限とし、不明扱いにして自動再送しない。終端がサービス応答より先に来た場合も短期キャッシュで照合する。ROS操作ごとにcorrelation_idを割り当て、操作種別・CAN要求番号・correlation_idで終端を照合する。壁時計ではなくローカル単調時計の期限を使用する。CAN要求番号は `PeerState` の16bitモジュラ前進窓で65535→1周回を許容しつつ直近再利用の誤照合を防ぐ（再起動をまたぐ識別はCAN v1の制約として未解決）。履歴32件、同時未解決サービス呼出し・キュー8件を上限とする。通常停止を含むESTOP以外はそれぞれ1枠を予約し、同一の未送信停止は同じ受付番号を返す。全枠が既にESTOP等で占有された場合の追加受付や物理停止は保証しない。

非停止操作は他の進行中操作がある間は受付を拒否する。停止要求は未送信の非停止操作を取り消すが、他の停止要求は保持する。未送信ESTOPは通常停止より先にサービスへ引き渡す。送信済み要求の取消しと状態依存の許否はC++側に委ねる。試験パネルは有効な操作用token取得後、他のHTTP操作処理中や状態更新待ちでも停止操作を許可する。サービス受付・通信状態はサーバで判定し、非停止操作には従来の確認ダイアログと進行中の禁止を維持する。個別の状態依存ボタン制御、操作権限・セッション、手動速度入力、物理非常停止との連携は後工程。ブラウザのESTOPボタンは物理非常停止ではなく、HTTP途絶中の停止を保証しない。

## 検証

[従来の検証記録](../verification/pi-web-operation-host.md)は人工フレームのみ。現在は[Web明示操作の隔離CAN結合検証](../verification/pi-web-operation-can-host.md)でHTTP→ROS→候補→実vcan→人工応答→HTTPの全経路を確認する。通常Launchにはsenderを追加せず、物理CAN・実機は起動しない。
