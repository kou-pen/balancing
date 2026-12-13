#include "balancing/control/controller/BalanceControl.hpp"
#include "balancing/control/estimator/LegKinematics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace balancing {
namespace {

bool validWheelLimits(float left_limit_nm, float right_limit_nm) noexcept
{
    return std::isfinite(left_limit_nm) && std::isfinite(right_limit_nm) &&
           left_limit_nm > 0.0f && right_limit_nm > 0.0f;
}

bool validLqrConfig(const LqrConfig& config) noexcept
{
    if (!config.verified || !std::isfinite(config.max_position_error_m) ||
        config.max_position_error_m <= 0.0f ||
        !std::isfinite(config.equilibrium_theta_rad) ||
        !std::isfinite(config.equilibrium_pitch_rad)) {
        return false;
    }
    for (unsigned j = 0; j < LqrOutputCount; ++j) {
        if (!std::isfinite(config.equilibrium[j])) {
            return false;
        }
        for (unsigned i = 0; i < LqrStateCount; ++i) {
            if (!std::isfinite(config.gain[j][i])) {
                return false;
            }
        }
    }
    return true;
}

bool validLegPdGains(const LegPdGains& gains) noexcept
{
    return gains.verified &&
           std::isfinite(gains.length_kp_n_m) && gains.length_kp_n_m >= 0.0f &&
           std::isfinite(gains.length_kd_n_s_m) && gains.length_kd_n_s_m >= 0.0f &&
           std::isfinite(gains.roll_kp_n_rad) && gains.roll_kp_n_rad >= 0.0f &&
           std::isfinite(gains.roll_kd_n_s_rad) && gains.roll_kd_n_s_rad >= 0.0f &&
           std::isfinite(gains.gravity_feedforward_n) && gains.gravity_feedforward_n >= 0.0f;
}

bool validYawPiGains(const YawPiGains& gains) noexcept
{
    return gains.verified &&
           std::isfinite(gains.kp_nm_s_rad) && gains.kp_nm_s_rad >= 0.0f &&
           std::isfinite(gains.ki_nm_rad) && gains.ki_nm_rad >= 0.0f &&
           std::isfinite(gains.integral_limit_nm) && gains.integral_limit_nm >= 0.0f &&
           std::isfinite(gains.max_dt_s) && gains.max_dt_s > 0.0f;
}

/*
 * 絶対的な脚長安全範囲はCADと実測で未決定なので、ここでは定義しない。
 * 負または0の測定長、NaN/Infだけを数学的に無効とする。
 */
bool measuredLengthsOk(const LegPdFeedback& feedback) noexcept
{
    return std::isfinite(feedback.left_length_m) &&
           std::isfinite(feedback.right_length_m) &&
           feedback.left_length_m > 0.0f && feedback.right_length_m > 0.0f;
}

bool allocateWheelsCore(float total_balance_nm, float yaw_delta_nm,
                        float left_limit_nm, float right_limit_nm,
                        WheelAllocation& result) noexcept
{
    if (!std::isfinite(total_balance_nm) || !std::isfinite(yaw_delta_nm)) {
        return false;
    }

    const float base_request = total_balance_nm * 0.5f;
    const float base_limit = std::min(left_limit_nm, right_limit_nm);
    const float base = std::clamp(base_request, -base_limit, base_limit);
    /* 共通成分を使った後の左右の余剰トルクだけをYawへ割り当てる。
     * 飽和は正常な制限動作であって、それだけではFAULTにしない。 */
    const float abs_base = std::fabs(base);
    const float yaw_limit = std::min(left_limit_nm - abs_base, right_limit_nm - abs_base);
    const float yaw = std::clamp(yaw_delta_nm, -yaw_limit, yaw_limit);

    result.available_yaw_nm = yaw_limit;
    result.base_each_nm = base;
    result.yaw_applied_nm = yaw;
    result.left_nm = base - yaw;
    result.right_nm = base + yaw;
    result.saturated = (base != base_request) || (yaw != yaw_delta_nm);
    return true;
}

bool computeLqrCore(const LqrConfig& config, const LqrState& state,
                    const LqrState& target, LqrTorque& torque) noexcept
{
    float error[LqrStateCount];
    const float current[LqrStateCount] = {
        state.theta_rad, state.theta_rate_rad_s, state.position_m,
        state.velocity_m_s, state.pitch_rad, state.pitch_rate_rad_s
    };
    const float desired[LqrStateCount] = {
        target.theta_rad, target.theta_rate_rad_s, target.position_m,
        target.velocity_m_s, target.pitch_rad, target.pitch_rate_rad_s
    };

    for (unsigned i = 0; i < LqrStateCount; ++i) {
        if (!std::isfinite(current[i]) || !std::isfinite(desired[i])) {
            return false;
        }
        error[i] = current[i] - desired[i];
        if (!std::isfinite(error[i])) {
            return false;
        }
    }
    /* 車輪の積算位置が走行で無制限に離れても、その誤差だけで
     * 必要以上のトルクを要求しないよう位置成分のみに制限を掛ける。 */
    error[LqrPosition] = std::clamp(error[LqrPosition],
                                    -config.max_position_error_m,
                                    config.max_position_error_m);

    /* u = u_eq - K(x - x_ref) を単精度floatのみで評価し、非有限結果を拒否する。 */
    float result[LqrOutputCount];
    for (unsigned j = 0; j < LqrOutputCount; ++j) {
        float value = config.equilibrium[j];
        for (unsigned i = 0; i < LqrStateCount; ++i) {
            value -= config.gain[j][i] * error[i];
        }
        if (!std::isfinite(value)) {
            return false;
        }
        result[j] = value;
    }

    torque.wheel_total_nm = result[LqrWheelTotal];
    torque.hip_total_nm = result[LqrHipTotal];
    return true;
}

bool computeLegSupportCore(const LegPdReference& reference, const LegPdGains& gains,
                           const LegPdFeedback& feedback, LegPdOutput& output) noexcept
{
    if (!reference.valid || !measuredLengthsOk(feedback) ||
        !std::isfinite(reference.common_length_m) ||
        !std::isfinite(reference.half_difference_m) ||
        reference.common_length_m <= 0.0f ||
        !std::isfinite(feedback.left_velocity_m_s) ||
        !std::isfinite(feedback.right_velocity_m_s) ||
        !std::isfinite(feedback.roll_rad) ||
        !std::isfinite(feedback.roll_rate_rad_s)) {
        return false;
    }

    const float left_ref = reference.common_length_m + reference.half_difference_m;
    const float right_ref = reference.common_length_m - reference.half_difference_m;
    if (!std::isfinite(left_ref) || !std::isfinite(right_ref) ||
        left_ref <= 0.0f || right_ref <= 0.0f) {
        return false;
    }

    /* Fleg=Kp*(Lref-L)-Kd*dL+Fgravity。
     * Froll=Kp_roll*(0-roll)-Kd_roll*droll。
     * 左右の力にそれぞれ+Froll/-Frollを加える。
     * 飽和クリップはここで行わない（ヤコビアン経由の各モータ値を優先）。 */
    const float roll = -gains.roll_kp_n_rad * feedback.roll_rad -
                       gains.roll_kd_n_s_rad * feedback.roll_rate_rad_s;
    const float left = gains.length_kp_n_m * (left_ref - feedback.left_length_m) -
                       gains.length_kd_n_s_m * feedback.left_velocity_m_s +
                       gains.gravity_feedforward_n + roll;
    const float right = gains.length_kp_n_m * (right_ref - feedback.right_length_m) -
                        gains.length_kd_n_s_m * feedback.right_velocity_m_s +
                        gains.gravity_feedforward_n - roll;
    if (!std::isfinite(roll) || !std::isfinite(left) || !std::isfinite(right)) {
        return false;
    }
    output.roll_differential_n = roll;
    output.left_force_n = left;
    output.right_force_n = right;
    return true;
}

bool stepYawCore(YawPiState& state, const YawPiGains& gains,
                 const YawPiInput& input, YawPiOutput& output) noexcept
{
    if (!std::isfinite(input.target_rate_rad_s) ||
        !std::isfinite(input.measured_rate_rad_s) ||
        !std::isfinite(input.dt_s) || input.dt_s <= 0.0f ||
        input.dt_s >= gains.max_dt_s ||
        !std::isfinite(input.available_delta_nm) ||
        input.available_delta_nm < 0.0f ||
        !std::isfinite(state.integral_nm)) {
        balance_math::resetYaw(state);
        return false;
    }

    /* BALANCING初回は初期化状態から計算。明示resetを忘れた
     * アクティブでないセッションの過去積分も採用しない。 */
    const float old_i = state.active ? state.integral_nm : 0.0f;
    const float error = input.target_rate_rad_s - input.measured_rate_rad_s;
    const float p = gains.kp_nm_s_rad * error;
    const float change = gains.ki_nm_rad * error * input.dt_s;
    const float i_max = gains.integral_limit_nm;
    const float capacity = input.available_delta_nm;
    float next_i = std::clamp(old_i + change, -i_max, i_max);

    /*
     * 積分候補が飽和方向へ押し続けるなら前回積分を維持する。
     * 反対方向の誤差は積分を戻すため、飽和中でも棄却しない。
     * 平衡トルクを削ってYawを優先する制御には変更しない。
     */
    const bool freeze = (p + next_i > capacity && next_i > old_i) ||
                        (p + next_i < -capacity && next_i < old_i);
    if (freeze) {
        next_i = old_i;
    }
    const float raw = p + next_i;
    const float applied = std::clamp(raw, -capacity, capacity);
    if (!std::isfinite(error) || !std::isfinite(p) || !std::isfinite(change) ||
        !std::isfinite(raw) || !std::isfinite(applied) || !std::isfinite(next_i)) {
        balance_math::resetYaw(state);
        return false;
    }
    state.integral_nm = next_i;
    state.active = true;
    output.delta_nm = applied;
    output.integral_nm = next_i;
    output.saturated = raw != applied;
    output.integral_frozen = freeze;
    return true;
}

LegPdFeedback legFeedback(const ControlSnapshot& state) noexcept
{
    return {state.legs[0].mechanism.lengthM,
            state.legs[1].mechanism.lengthM,
            state.legs[0].mechanism.lengthRateMps,
            state.legs[1].mechanism.lengthRateMps,
            state.body.rollRad, state.body.rollRateRadS};
}

LqrState lqrState(const ControlSnapshot& state) noexcept
{
    // LQRの仮想脚θは左右平均、機体Pitchは別状態φ。
    // 推定器で鉛直基準へ揃えた角度・角速度をそのまま使う。
    const auto& left = state.legs[0];
    const auto& right = state.legs[1];
    return {
        0.5f * (left.thetaVerticalRad + right.thetaVerticalRad),
        0.5f * (left.thetaVerticalRateRadS + right.thetaVerticalRateRadS),
        state.chassis.positionM, state.chassis.velocityMps,
        state.body.pitchRad, state.body.pitchRateRadS
    };
}

} // namespace

namespace balance_math {
/*
 * 2輪の合計バランストルクをまず左右同量に分け、そのあとYaw差動を配分する。
 * 左右個別の上限が異なるときは小さい側を共通成分の上限とし、
 * 残容量の範囲でのみYawを入れるため、姿勢保持を優先する。
 */
bool allocateWheels(float total_balance_nm, float yaw_delta_nm,
                      float left_limit_nm, float right_limit_nm,
                      WheelAllocation& result) noexcept
{
    result = {};
    if (!validWheelLimits(left_limit_nm, right_limit_nm)) {
        return false;
    }
    return allocateWheelsCore(total_balance_nm, yaw_delta_nm,
                              left_limit_nm, right_limit_nm, result);
}

/*
 * 6状態誤差と2×6ゲインの純粋な行列積。配置順を構造体レイアウトに
 * 依存させず、状態・目標の単位付きフィールドから明示的に転記する。
 * 状態/ゲイン/平衡入力を外部で検証するまでARM条件は満たされない。
 */
bool computeLqr(const LqrConfig& config, const LqrState& state,
                const LqrState& target, LqrTorque& torque) noexcept
{
    torque = {};
    if (!validLqrConfig(config)) {
        return false;
    }
    return computeLqrCore(config, state, target, torque);
}

/*
 * この操作はARM遷移直前、上位安全層で左右RS06の鮮度を判定し、
 * 観測スナップショットを確定した後に限る。新規時刻の判定を重複実装しない。
 * 途中で失敗した場合に前回の脚長目標を再利用させないため、先に無効化する。
 * 差分を半分として持てば初期目標は左右の測定長を正確に再現できる。
 */
bool captureLegReference(LegPdReference& reference, const LegPdFeedback& feedback,
                         bool disarmed) noexcept
{
    reference = {};
    if (!disarmed || !measuredLengthsOk(feedback)) {
        return false;
    }

    // 0.5fを先に掛けて大値同士の和による中間オーバーフローを避ける。
    const float common = 0.5f * feedback.left_length_m + 0.5f * feedback.right_length_m;
    const float delta = 0.5f * feedback.left_length_m - 0.5f * feedback.right_length_m;
    if (!std::isfinite(common) || !std::isfinite(delta) || common <= 0.0f) {
        return false;
    }
    reference.common_length_m = common;
    reference.half_difference_m = delta;
    reference.valid = true;
    return true;
}

/*
 * D成分は目標値の微分を用いない。ARM直後に参照値をラッチしたときの
 * 微分キックを避け、実際のRS06速度から計算した伸縮速度のみを使う。
 * Rollは水平(0 rad)を目標にし、左+・右-の抽象差動と定義する。
 * 実機の力方向/符号は未検証なので、CANへは一切接続しない。
 */
bool computeLegSupport(const LegPdReference& reference, const LegPdGains& gains,
                       const LegPdFeedback& feedback, LegPdOutput& output) noexcept
{
    output = {};
    if (!validLegPdGains(gains)) {
        return false;
    }
    return computeLegSupportCore(reference, gains, feedback, output);
}

/*
 * 積分をセッション間で持ち越すと、再ARM時に停止中の誤差だけで
 * 急なYaw差動が生じる。FAULT/モード変更の責務をこの状態に閉じ込める。
 */
void resetYaw(YawPiState& state) noexcept
{
    state = {};
}

/*
 * 単位は e [rad/s], dt [s], Ki [N m/rad] なので
 * 積分増分 Ki*e*dt は [N m]。差動指令ΔTはallocateWheelsで
 * 左側から減算、右側へ加算される（車輪順序を逆にしない）。
 *
 * 積分器に出力上限をそのまま適用しない。積分自体の上限と
 * 現在の車輪余力は異なり、後者はLQR倒立トルクにより変化する。
 * 候補積分が現在の飽和を悪化させるときだけ候補を棄却し、
 * 誤差反転による積分解消は許す。外部の配分器でも最終クリップが必要。
 */
bool stepYaw(YawPiState& state, const YawPiGains& gains,
             const YawPiInput& input, YawPiOutput& output) noexcept
{
    output = {};

    /* 鮮度・通信断の判断は安全状態機械に集約する。
     * 本層はBALANCING以外で差動を出さず積分を持ち越さない。
     * 安全層が判断を終えた後に、制御周期ごとに本関数を呼ぶ。 */
    if (!input.balancing) {
        resetYaw(state);
        return true;
    }
    if (!validYawPiGains(gains)) {
        resetYaw(state);
        return false;
    }
    return stepYawCore(state, gains, input, output);
}

} // namespace balance_math

BalanceControl::BalanceControl(const BalanceControlConfig& config,ControlDomain domain) noexcept
    : config_{config}, domain_{domain},
      positionRefConfigValid_{
          std::isfinite(config_.lqr.max_position_error_m) &&
          config_.lqr.max_position_error_m > 0.0f &&
          std::isfinite(config_.positionReturnTimeS) &&
          config_.positionReturnTimeS > 0.0f},
      configValid_{
          positionRefConfigValid_ &&
          validLqrConfig(config_.lqr) &&
          validLegPdGains(config_.legPd) &&
          validYawPiGains(config_.yawPi) &&
          validWheelLimits(config_.wheelTorqueLimitNm[0], config_.wheelTorqueLimitNm[1]) &&
          (!config_.gasCylinder.installed ||
           (config_.gasCylinder.verified && config_.gasCylinder.evaluate != nullptr))}
{
}

bool BalanceControl::initialize(const ControlSnapshot& snapshot) noexcept
{
    reset();
    // 構築時の形式検査は計算開始後だけでなくARM前にも適用する。
    // 上位がmodelVerifiedを誤ってtrueにしても、無効ゲイン等で
    // RS06有効化セッションを開始させない。未装着ばねの扱いは従来通り。
    // 起動時の用途と推定値の由来が異なる場合、目標を捕捉しない。
    if (!configValid_ || snapshot.fixtureOnly!=(domain_==ControlDomain::Fixture)) {
        return false;
    }
    const auto measured = legFeedback(snapshot);
    // ARM時の固定脚長目標は左右の現測定値から取得する(MOTOR-159)。
    // Roll/脚長PDのD項は実伸縮速度だけを使うので目標の飛びを持ち込まない。
    return balance_math::captureLegReference(legReference_, measured, true);
}

std::optional<float> BalanceControl::advancePositionReference(
    float previous, float measured, float speed, float dt) const noexcept
{
    if (!positionRefConfigValid_ || !std::isfinite(previous) || !std::isfinite(measured) ||
        !std::isfinite(speed) || !std::isfinite(dt) || dt <= 0.0f) {
        return std::nullopt;
    }
    const float limit = config_.lqr.max_position_error_m;
    const float error = previous - measured;
    if (!std::isfinite(error)) {
        return std::nullopt;
    }
    // 停止時は目標位置を固定保持し、外乱で現在位置へ無限に追従させない。
    // 非ゼロ速度時のみ速度*dtを進め、いずれの場合も誤差を±limit内に制限する。
    if (speed == 0.0f) {
        if (error > limit) {
            const float result = measured + limit;
            return std::isfinite(result) ? std::optional<float>{result} : std::nullopt;
        }
        if (error < -limit) {
            const float result = measured - limit;
            return std::isfinite(result) ? std::optional<float>{result} : std::nullopt;
        }
        return previous;
    }
    const float nextError = error + speed * dt;
    const float result = measured + std::clamp(nextError, -limit, limit);
    if (!std::isfinite(nextError) || !std::isfinite(result)) {
        return std::nullopt;
    }
    return result;
}

std::optional<BalanceControlOutput> BalanceControl::compute(
    const ControlSnapshot& snapshot, const BalanceReference& reference) noexcept
{
    if (!configValid_ || !legReference_.valid || snapshot.elapsed.count() <= 0 ||
        snapshot.fixtureOnly!=(domain_==ControlDomain::Fixture)) {
        reset();
        return std::nullopt;
    }

    // 参照生成器はSILの外。固定位置へ戻るか移動基準を使うかを
    // 勝手に決定しないため、callerが渡した位置・速度をそのまま使う。
    const LqrState target{
        config_.lqr.equilibrium_theta_rad, 0.0f, reference.positionM,
        reference.forwardVelocityMps, config_.lqr.equilibrium_pitch_rad, 0.0f
    };
    LqrTorque balance{};
    const auto state = lqrState(snapshot);
    if (!computeLqrCore(config_.lqr, state, target, balance)) {
        reset();
        return std::nullopt;
    }

    const auto measured = legFeedback(snapshot);
    LegPdOutput support{};
    if (!computeLegSupportCore(legReference_, config_.legPd, measured, support)) {
        reset();
        return std::nullopt;
    }

    // 倒立共通成分を先に確保し、残る左右差動容量だけをYaw PIへ渡す。
    // 既存の優先配分・積分凍結規則を再利用し、同じ飽和式を二重実装しない。
    WheelAllocation base{};
    if (!allocateWheelsCore(balance.wheel_total_nm, 0.0f,
                            config_.wheelTorqueLimitNm[0],
                            config_.wheelTorqueLimitNm[1], base)) {
        reset();
        return std::nullopt;
    }
    const float availableYawNm = base.available_yaw_nm;
    const YawPiInput yawInput{
        reference.yawRateRadS, snapshot.body.yawRateRadS,
        static_cast<float>(snapshot.elapsed.count()) * 1.0e-6f,
        availableYawNm, true
    };
    YawPiOutput yaw{};
    if (!stepYawCore(yawState_, config_.yawPi, yawInput, yaw)) {
        reset();
        return std::nullopt;
    }
    // stepYawは上の残余容量で制限済み。同じ共通成分の再配分は不要。
    const float leftNm = base.base_each_nm - yaw.delta_nm;
    const float rightNm = base.base_each_nm + yaw.delta_nm;

    // LQRは両脚合計の仮想トルクを返すので、初期の左右均等配分を適用。
    // VMCでは脚長/Roll支持力と均等な仮想トルクを機構軸へ変換する。
    // モータ軸への変換・最終制限はMotorCommandで行う。
    std::array<float, 4> joints{};
    for (std::size_t leg = 0; leg < 2; ++leg) {
        std::array<float, 2> torque{};
        const float forceN = leg == 0 ? support.left_force_n : support.right_force_n;
        // StateEstimatorの解析Jをそのまま渡し、旧Cの中間構造体へコピーしない。
        if (!LegKinematics::virtualToJointTorque(snapshot.legs[leg].mechanism,
                                                 forceN, balance.hip_total_nm * 0.5f, torque)) {
            reset();
            return std::nullopt;
        }
        joints[2 * leg] = torque[0];
        joints[2 * leg + 1] = torque[1];
    }
    // 補助力は同じ機構座標のトルクへ換算済みで受け取る。
    // VMC後に一度だけ差し引き、モータ軸変換や最終制限を重複させない。
    const auto& gas = config_.gasCylinder;
    if (gas.installed) {
        // 全軸の明示出力を要求し、書き忘れを補償ゼロと誤認しない。
        std::array<float, 4> assist{};
        assist.fill(std::numeric_limits<float>::quiet_NaN());
        if (!gas.evaluate(snapshot, assist)) {
            reset();
            return std::nullopt;
        }
        for (std::size_t axis = 0; axis < joints.size(); ++axis) {
            const float corrected = joints[axis] - assist[axis];
            if (!std::isfinite(assist[axis]) || !std::isfinite(corrected)) {
                reset();
                return std::nullopt;
            }
            joints[axis] = corrected;
        }
    }
    // 出力は機構軸の数学値であり、検証済みモータ指令には変換しない。
    return BalanceControlOutput{
        joints, {leftNm, rightNm},
        balance.wheel_total_nm, yaw.delta_nm,
        base.saturated || yaw.saturated,
        yaw.integral_frozen, domain_==ControlDomain::Fixture
    };
}

void BalanceControl::reset() noexcept
{
    legReference_ = {};
    balance_math::resetYaw(yawState_);
}

} // namespace balancing
