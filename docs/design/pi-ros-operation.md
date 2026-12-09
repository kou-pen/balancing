# Raspberry Pi — 明示操作の受付と試験用送信候補

対象：BOARD-PI-001、BEHAV-001、PROTO-PWR-001、PROTO-REMOTE-001、Issue #110。
[OperationGate.hpp](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_can/include/balancing/pi/OperationGate.hpp) /
[OperationGate.cpp](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_can/src/OperationGate.cpp) はROS非依存の事前検査・既存Codecによる候補生成。
[CanReceiveNode.cpp](https://github.com/kou-pen/balancing/blob/2f305b6c34ed9a7fd7c4dd6eb87670100f86d2f2/raspberry_pi/src/balancing_can/src/CanReceiveNode.cpp) は同じPeerStateを所有し、試験モードでサービス・候補・応答終端を接続する。

## 実装の範囲

通常起動では受信専用。読取専用の enable_operation_test=true を起動時に指定した場合だけ robot/operate、robot/operation_result、operation_frame_candidate を生成する。候補は人工フレーム試験用であり、ros2_socketcanのto_can_busには接続しない。実機やvcanへの送信経路をまだ提供しない。既存CAN ID・STM32の安全状態機械は変更しない。

| 操作 | 試験用のPi事前条件 |
|---|---|
| POWER_ON | 電源OFFまたはFAULT、運転DISARMEDまたはFAULT |
| ARM | 電源ON、運転DISARMED、CAN_REMOTE、両故障ビット0 |
| CLEAR_FAULT | 電源ON、運転FAULT |
| SELECT_SOURCE | 運転DISARMED、source=0/1 |
| POWER_OFF / DISARM / ESTOP | 状態鮮度・既存応答待ちに依存しない |

非停止操作は両基板の新鮮な状態報告と、他の操作応答待ちがないことを共通条件にする。未知の操作番号・不正sourceは拒否。停止は他宛先も含め応答待ちを取消し、両状態を失効させる。試験consumerがない場合は引渡せないため拒否（停止時もキャッシュ失効）。これは今回の保守的な試験受付案であり、実機操作許可として確定していない。機構安全・中立・原因解消は各基板が最終判定し、Piは未割当フラグから成立を推定しない。

## 受付から結果まで

<pre class="mermaid">
sequenceDiagram
    participant C as 試験クライアント
    participant N as CANノード（試験モード）
    participant P as PeerState
    participant T as 人工フレームconsumer
    C->>N: robot/operate
    N->>P: 状態鮮度・pending確認
    N->>N: OperationGate / 既存Codec
    N->>T: operation_frame_candidate
    N->>P: 引渡し済み番号を登録
    N-->>C: submission / request_id
    T-->>N: from_can_bus（人工応答）
    N->>P: 種別・番号・宛先・時刻照合
    N-->>C: robot/operation_result
    N->>P: 旧状態を失効
    T-->>N: 新規状態報告
    N-->>C: power/status・robot/status
</pre>

- SUBMITTEDは試験候補のローカルpublish後の受付で、バス送信やMCU受理ではない。ESTOP等の照合不能な停止はSUBMITTED_UNTRACKED。番号はプロセス内で1から単調増加し、65535の次は1へ周回する（`PeerState`の16bitモジュラ前進窓 `1 <= (uint16_t)(id - lastId) < 0x8000` で直近番号の再利用による遅延応答誤照合を防止）。CAN v1の再起動前応答との識別は未解決。ROS内ではOperateのcorrelation_idをOperationResultへ引き継ぐ。Webは操作ごとのUUID等で照合し、空はCLI互換。全ROSクライアントの型再生成・再ビルドが必要。
- MATCHEDは既存CodecとPeerStateによる照合済み応答（拒否応答も含む）。応答でONやBALANCINGを作らない。TIMEOUT、CANCELLED（停止・エラー通知・他基板ESTOP・時計不連続）、TRANSPORT_ERROR（試験consumer消失等）は終端。終端は一度だけ発行し、終端後の古い状態を次の非停止操作の許可に使わない。新規状態報告が必要。自動再送なし。
- response_max_age_msは試験モードでのみ宣言し、既定500 ms、1〜60000 msの読取専用。試験は800 ms。結果トピックはreliable/volatile/depth16、候補はreliable/volatile/depth1。実機用期限・送信滞留・優先順・送信完了確認・認証は未確定。ROS publish例外は失効と拒否、既に引渡した非停止候補の照合登録に失敗した場合はSUBMITTEDとTRANSPORT_ERRORを通知する。プロセス停止や通信断で終端を受信できない場合はクライアント側で不明扱い。停止候補送信を物理非常停止と同一視しない。

[検証記録](../verification/pi-ros-operation-host.md)。[隔離vcan結合試験](../development/pi-vcan-test.md)の4試験群に合格（ユーザー実行ログ）。残る送信境界の課題は送信滞留・受信欠落・再起動境界の検証。実機操作の有効化は別承認。
