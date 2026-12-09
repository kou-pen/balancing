# SUBMITTEDの終端通知。CAN応答による受理と実際の電源・運転状態は別。
uint8 MATCHED=1
uint8 TIMEOUT=2
uint8 CANCELLED=3
uint8 TRANSPORT_ERROR=4
# CAN v1 共通ResultCode。completion=MATCHED時のみ有効。
uint8 ACCEPTED=0
uint8 ALREADY_IN_STATE=1
uint8 BUSY=2
uint8 SAFETY_REJECTED=3
uint8 INVALID_REQUEST=4
uint8 UNAUTHORIZED=5

# ROS発行時刻。要求期限の計算には使わない。
builtin_interfaces/Time stamp
# 操作番号はOperate.Requestの定数。操作番号とrequest_idを組にして照合する。
uint8 operation
uint16 request_id
# 受付時のROS識別子をそのまま返す。CAN v1の形式は不変。
string<=32 correlation_id
uint8 completion
# MATCHED以外では無効。受理結果はPowerStatus/RobotStatusを書き換えない。
uint8 wire_result
