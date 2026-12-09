#include "balancing/control/filter/ImuAttitudeSource.hpp"
#include <cmath>
#include <limits>

namespace balancing {
namespace attitude_math {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kTau = 6.28318530717958647692f;
constexpr float kThreePi = 3.0f * kPi;

/*
 * 数学fixtureで使用する機体座標はX前、Y左、Z上。
 * この符号とBNO055の物理取付が一致するかはまだ測定していない。
 * 取付マップの軸並べ替え・符号反転は外部で検証した設定でのみ行う。
 * Yaw積分角を加速度から推定することは原理的に不可能なので扱わない。
 */
static bool validMount(const ImuMount& map) noexcept
{
    if (!map.verified) {
        return false;
    }
    unsigned mask = 0u;
    int sign_product = 1;
    unsigned inversions = 0u;
    for (unsigned i = 0u; i < 3u; ++i) {
        if (map.sensor_index[i] >= 3u ||
            (map.direction[i] != 1 && map.direction[i] != -1)) {
            return false;
        }
        const unsigned bit = 1u << map.sensor_index[i];
        if ((mask & bit) != 0u) {
            return false; /* 同じセンサ軸を複数機体軸へ割当てない。 */
        }
        mask |= bit;
        sign_product *= static_cast<int>(map.direction[i]);
        for (unsigned j = 0u; j < i; ++j) {
            inversions += static_cast<unsigned>(map.sensor_index[j] > map.sensor_index[i]);
        }
    }
    /*
     * 回転行列の行列式は+1である必要がある。軸入替の偶奇と
     * 各軸符号の積から判定し、鏡像変換（det=-1）を拒否する。
     * 実際の取付角が90度刻みでない場合はこの単純モデルでは扱えない。
     */
    return mask == 7u && (inversions % 2u == 0u ? 1 : -1) * sign_product == 1;
}

static bool validConfig(const AttitudeFilterConfig& c) noexcept
{
    return c.verified && validMount(c.mount) &&
           c.bias_samples_required >= 2u &&
           std::isfinite(c.gravity_min_m_s2) && c.gravity_min_m_s2 > 0.0f &&
           std::isfinite(c.gravity_max_m_s2) &&
           c.gravity_max_m_s2 > c.gravity_min_m_s2 &&
           std::isfinite(c.gyro_tau_s) && c.gyro_tau_s >= 0.0f &&
           std::isfinite(c.max_sample_dt_s) && c.max_sample_dt_s > 0.0f &&
           std::isfinite(c.stationary_gyro_max_rad_s) && c.stationary_gyro_max_rad_s > 0.0f;
}

static bool mappedSample(const ImuMount& map, const ImuSample& sample,
                         float accel[3], float gyro[3]) noexcept
{
    /* 値を置換し終えてから後段へ渡す。NaNを一軸でも通すと
     * atan2や積分へ連鎖するため、6つすべての入力を事前確認する。 */
    for (unsigned i = 0u; i < 3u; ++i) {
        if (!std::isfinite(sample.accel_m_s2[i]) ||
            !std::isfinite(sample.gyro_rad_s[i])) {
            return false;
        }
    }
    for (unsigned i = 0u; i < 3u; ++i) {
        const unsigned source = map.sensor_index[i];
        const float sign = static_cast<float>(map.direction[i]);
        accel[i] = sign * sample.accel_m_s2[source];
        gyro[i] = sign * sample.gyro_rad_s[source];
    }
    return true;
}

static bool gravityUsableSq(const AttitudeFilterState& filter, float norm_sq) noexcept
{
    /*
     * 重力方向でPitch/Rollを補正できるのは、加速度が主に重力を表す時。
     * 二乗ノルムを比較してhypotfを省き、範囲外なら校正時は拒否、動作中はジャイロのみを使う。
     */
    return std::isfinite(norm_sq) &&
           norm_sq >= filter.gravity_min_sq &&
           norm_sq <= filter.gravity_max_sq;
}

static float gravityPitch(float ax, float ayz_sq) noexcept
{
    /* X前・Y左・Z上の数学fixture:
     * pitch = atan2(-aX, sqrt(aY^2+aZ^2))。取付符号は外部照合が必要。 */
    return std::atan2(-ax, std::sqrt(ayz_sq));
}

static float gravityRoll(const float a[3]) noexcept
{
    /* roll = atan2(aY,aZ)。逆さ姿勢でも±π境界での角度差を扱う。 */
    return std::atan2(a[1], a[2]);
}

static float wrapAngle(float a) noexcept
{
    /* -π..πへ正規化。通常域は分岐のみで処理し、±3π外のみfmodへ落とす。 */
    if (a >= -kPi && a <= kPi) {
        return a;
    }
    if (a > kPi && a <= kThreePi) {
        return a - kTau;
    }
    if (a < -kPi && a >= -kThreePi) {
        return a + kTau;
    }
    a = std::fmod(a, kTau);
    if (a > kPi) {
        a -= kTau;
    } else if (a <= -kPi) {
        a += kTau;
    }
    return a;
}

bool initialize(AttitudeFilterState& filter, const AttitudeFilterConfig& config) noexcept
{
    /* 不正な再初期化要求でも旧バイアスを保持して推定を継続しない。 */
    filter = {};
    if (!validConfig(config)) {
        return false;
    }
    filter.config = config;
    filter.gravity_min_sq = config.gravity_min_m_s2 * config.gravity_min_m_s2;
    filter.gravity_max_sq = config.gravity_max_m_s2 * config.gravity_max_m_s2;
    filter.stationary_gyro_max_sq =
        config.stationary_gyro_max_rad_s * config.stationary_gyro_max_rad_s;
    filter.initialized = true;
    return true;
}

bool addStaticSample(AttitudeFilterState& filter, const ImuSample& sample,
                     bool stationary_proven, bool new_measurement_proven,
                     std::uint64_t stamp_us, std::uint64_t now_us) noexcept
{
    /*
     * 単に加速度ノルムが重力相当でも、機体の等速回転や並進は識別不能。
     * 静止が外部で確認されたサンプルだけをバイアスの平均に使う。
     * 同じセンサ値を再度読んだだけならカウントを増やさない。
     */
    if (!filter.initialized || filter.bias_ready) return false;
    const auto discardAccumulation = [&] {
        filter.gyro_sum_rad_s = {};
        filter.bias_samples_collected = 0;
    };
    // 重複・旧報告では状態を変えない。真の新規観測で静止が崩れたら積算を破棄。
    if (!new_measurement_proven || stamp_us > now_us ||
        (filter.has_last_calibration_stamp && stamp_us <= filter.last_calibration_stamp_us)) {
        return false;
    }
    if (filter.has_last_calibration_stamp) {
        const std::uint64_t delta_us = stamp_us - filter.last_calibration_stamp_us;
        if (delta_us > std::numeric_limits<std::uint32_t>::max() ||
            static_cast<float>(static_cast<std::uint32_t>(delta_us)) * 1.0e-6f >
                filter.config.max_sample_dt_s) {
            discardAccumulation();
        }
    }
    filter.last_calibration_stamp_us = stamp_us;
    filter.has_last_calibration_stamp = true;
    if (!stationary_proven) {
        discardAccumulation();
        return false;
    }
    float a[3];
    float gyro[3];
    if (!mappedSample(filter.config.mount, sample, a, gyro)) {
        discardAccumulation();
        return false;
    }
    const float accel_sq = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
    const float gyro_sq = gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2];
    if (!gravityUsableSq(filter, accel_sq) || !std::isfinite(gyro_sq) ||
        gyro_sq > filter.stationary_gyro_max_sq) {
        discardAccumulation();
        return false;
    }

    float next_sum[3];
    for (unsigned i = 0u; i < 3u; ++i) {
        next_sum[i] = filter.gyro_sum_rad_s[i] + gyro[i];
        if (!std::isfinite(next_sum[i])) {
            discardAccumulation();
            return false;
        }
    }
    const std::uint32_t next_count = filter.bias_samples_collected + 1u;
    if (next_count == filter.config.bias_samples_required) {
        /* 平均静止値を以後の角速度から差し引く。
         * 収束や熱ドリフトの妥当性は実機で別途検証が必要。 */
        float bias[3];
        const float inv_count = 1.0f / static_cast<float>(next_count);
        for (unsigned i = 0u; i < 3u; ++i) {
            const float average = next_sum[i] * inv_count;
            if (!std::isfinite(average)) {
                discardAccumulation();
                return false;
            }
            bias[i] = average;
        }
        for (unsigned i = 0u; i < 3u; ++i) {
            filter.gyro_bias_rad_s[i] = bias[i];
        }
        filter.bias_ready = true;
    }
    for (unsigned i = 0u; i < 3u; ++i) {
        filter.gyro_sum_rad_s[i] = next_sum[i];
    }
    filter.bias_samples_collected = next_count;
    return true;
}

bool update(AttitudeFilterState& filter, const ImuSample& sample,
            bool new_measurement_proven, std::uint64_t stamp_us,
            std::uint64_t now_us, AttitudeEstimate& out) noexcept
{
    out = {};
    if (!filter.initialized || !filter.bias_ready ||
        !new_measurement_proven || stamp_us > now_us ||
        (filter.latest.valid && stamp_us <= filter.latest.stamp_us) ||
        (!filter.latest.valid && filter.has_last_calibration_stamp &&
         stamp_us <= filter.last_calibration_stamp_us)) {
        return false;
    }
    float a[3];
    float gyro[3];
    if (!mappedSample(filter.config.mount, sample, a, gyro)) {
        return false;
    }
    float corrected[3];
    for (unsigned i = 0u; i < 3u; ++i) {
        corrected[i] = gyro[i] - filter.gyro_bias_rad_s[i];
        if (!std::isfinite(corrected[i])) {
            return false;
        }
    }

    const float ayz_sq = a[1] * a[1] + a[2] * a[2];
    const float accel_sq = a[0] * a[0] + ayz_sq;
    const bool accel_ok = gravityUsableSq(filter, accel_sq);
    const float acc_pitch = accel_ok ? gravityPitch(a[0], ayz_sq) : 0.0f;
    const float acc_roll = accel_ok ? gravityRoll(a) : 0.0f;
    AttitudeEstimate next{};
    next.valid = true;
    next.accel_fused = accel_ok;
    next.stamp_us = stamp_us;
    /*
     * ここに格納する値はセンサ軸を機体軸へ回したbody angular rate。
     * Euler角微分は一般にRoll/Pitch/Yawの姿勢に依存するため、
     * body X=Roll微分、body Y=Pitch微分、body Z=Yaw微分が成立するのは
     * 小角・結合無視の近似領域に限る。実機で大姿勢へ適用してはいけない。
     */
    next.roll_rate_rad_s = corrected[0];
    next.pitch_rate_rad_s = corrected[1];
    next.yaw_rate_rad_s = corrected[2];

    if (!filter.latest.valid) {
        /* 最初の絶対Pitch/Rollは重力方向が使える場合だけ確定。
         * 静止校正済みでも重力範囲外のサンプルでは初期姿勢を捏造しない。 */
        if (!accel_ok) {
            return false;
        }
        next.pitch_rad = acc_pitch;
        next.roll_rad = acc_roll;
    } else {
        /*
         * サンプル時刻の差を積分時間とし、500 Hzの制御呼出し頻度を
         * IMUの新規測定周期として代用しない。長い欠落があるときは
         * 不確実な予測で姿勢をつながず失敗し、明示的な再初期化を必要とする。
         */
        const std::uint64_t delta_us = stamp_us - filter.latest.stamp_us;
        if (delta_us == 0u || delta_us > std::numeric_limits<std::uint32_t>::max()) {
            return false;
        }
        const float dt_s = static_cast<float>(static_cast<std::uint32_t>(delta_us)) * 1.0e-6f;
        if (!(dt_s > 0.0f) || dt_s > filter.config.max_sample_dt_s) {
            return false;
        }
        const float predicted_pitch =
            wrapAngle(filter.latest.pitch_rad + next.pitch_rate_rad_s * dt_s);
        const float predicted_roll =
            wrapAngle(filter.latest.roll_rad + next.roll_rate_rad_s * dt_s);
        if (!std::isfinite(predicted_pitch) || !std::isfinite(predicted_roll)) {
            return false;
        }
        if (accel_ok) {
            /*
             * 相補フィルタを最短角度差で補正：
             * angle = predict + (1-alpha) * wrap(acc_angle - predict)。
             * 重力ノルムが範囲外のときは補正を止め、ジャイロのみ積分する。
             */
            const float correction = dt_s / (filter.config.gyro_tau_s + dt_s);
            next.pitch_rad = wrapAngle(
                predicted_pitch + correction * wrapAngle(acc_pitch - predicted_pitch));
            next.roll_rad = wrapAngle(
                predicted_roll + correction * wrapAngle(acc_roll - predicted_roll));
        } else {
            next.pitch_rad = predicted_pitch;
            next.roll_rad = predicted_roll;
        }
    }

    if (!std::isfinite(next.pitch_rad) || !std::isfinite(next.roll_rad)) {
        return false;
    }
    /* 全ての演算が成功した場合だけ内部状態と元の測定時刻を確定する。
     * 失敗時は旧推定値が残るが、出力outはゼロで呼出側が失敗を判断できる。 */
    filter.latest = next;
    out = next;
    return true;
}

} // namespace attitude_math

ImuAttitudeSource::ImuAttitudeSource(const AttitudeFilterConfig& config) noexcept
{
    (void)attitude_math::initialize(filter_, config);
}

void ImuAttitudeSource::invalidate() noexcept
{
    recoveryRequired_ = true;
    filter_.latest.valid = false;
    if (!filter_.bias_ready) {
        filter_.gyro_sum_rad_s = {};
        filter_.bias_samples_collected = 0;
    }
}

void ImuAttitudeSource::reset(bool recalibrate) noexcept
{
    if (!filter_.initialized) return;
    if (recalibrate) {
        const auto config = filter_.config;
        (void)attitude_math::initialize(filter_, config);
    }
    filter_.latest.valid = false;
    recoveryRequired_ = false;
    // 過去の測定時刻は保持し、再シード後も同一観測を再使用しない。
}

bool ImuAttitudeSource::accept(const TimedImuSample& s, bool stationaryProven,
                               std::uint64_t nowUs) noexcept
{
    if (!filter_.initialized || recoveryRequired_ || !s.newMeasurementProven ||
        s.earliestUs > s.completedAtUs || s.completedAtUs > nowUs ||
        nowUs - s.earliestUs >= 50000 ||
        (lastAcceptedStamp_ && s.earliestUs <= *lastAcceptedStamp_)) {
        return false;
    }
    lastAcceptedStamp_ = s.earliestUs;
    if (!filter_.bias_ready) {
        return attitude_math::addStaticSample(filter_, s.value, stationaryProven, true,
                                              s.earliestUs, nowUs);
    }
    // 最初の重力シード失敗は待機を続ける。運転中の連続性喪失は無効化し、
    // 非駆動状態で明示resetされるまで別の姿勢を出力しない。
    const bool hadEstimate = filter_.latest.valid;
    AttitudeEstimate estimate{};
    if (!attitude_math::update(filter_, s.value, true, s.earliestUs, nowUs, estimate)) {
        if (hadEstimate) invalidate();
        return false;
    }
    return true;
}

ImuAttitude ImuAttitudeSource::attitude(std::uint64_t nowUs) const noexcept
{
    const auto& e = filter_.latest;
    const bool valid = !recoveryRequired_ && e.valid && e.stamp_us <= nowUs;
    return {e.stamp_us, e.pitch_rad, e.roll_rad, e.pitch_rate_rad_s, e.roll_rate_rad_s,
            e.yaw_rate_rad_s, valid, valid && nowUs - e.stamp_us < 50000};
}

} // namespace balancing
