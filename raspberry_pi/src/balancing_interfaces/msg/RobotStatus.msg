# PROTO-REMOTE-001: ROBOT_STATUSの受信状態。REMOTE_RESULTとは別。
uint8 DISARMED=0
uint8 ARMING=1
uint8 BALANCING=2
uint8 FAULT=3
uint8 USB_DUALSENSE=0
uint8 CAN_REMOTE=1

# ROS時刻は発行時刻。MCU計測時刻や単調時計の絶対値ではない。
builtin_interfaces/Time stamp
# 観測未取得時はfalse。旧値は保持してもよいがfresh=falseなら有効扱いしない。
bool has_sample
bool fresh
# Pi受信から発行までの単調時計による経過 [us]。has_sample=false時は無効。
uint64 sample_age_us
# この基板宛ての照合対象が残っているか。状態成立とは独立。
bool request_pending

# ワイヤ状態、選択元と生ビット。has_sample=false時は全フィールド無効。
uint8 state
uint8 source
uint16 flags
uint16 fault_bits
uint16 validity
