# 新規の有効なCAN観測のみを配信する。stampはROS発行時刻。
builtin_interfaces/Time stamp
# Pi受信から発行までの単調時計による経過 [us]。MCU計測時刻ではない。
uint64 sample_age_us
# Pitch/Roll角 [rad]。
float32 pitch_rad
float32 roll_rad
