# 新規の有効なCAN観測のみを配信する。stampはROS発行時刻。
builtin_interfaces/Time stamp
# Pi受信から発行までの単調時計による経過 [us]。MCU計測時刻ではない。
uint64 sample_age_us
# F446が報告した前後速度目標 [m/s] とYaw角速度目標 [rad/s]。
float32 velocity_mps
float32 yaw_rate_rad_s
