# 新規の有効なCAN観測のみを配信する。stampはROS発行時刻。
builtin_interfaces/Time stamp
# Pi受信から発行までの単調時計による経過 [us]。MCU計測時刻ではない。
uint64 sample_age_us
# 前後位置 [m]、速度 [m/s]。地図座標・Odometryとは異なる。
float32 position_m
float32 velocity_mps
