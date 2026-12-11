#include "balancing/control/estimator/LegKinematics.hpp"
#include <algorithm>
#include <cmath>

namespace balancing {
/*
 * 旧円交点fixtureとCAD六節リンク候補を分離して計算する。
 * 実物の接続・出力点・原点が確認されるまで実機トルク指令へ使わない。
 */
namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kTau = 2.0f * kPi;
constexpr float kThreePi = 3.0f * kPi;

/* 入力2軸のうち片側だけでもNaN/Infなら拘束式・ヤコビアンに伝播する。 */
bool finitePair(const std::array<float, 2>& pair) noexcept
{
    return std::isfinite(pair[0]) && std::isfinite(pair[1]);
}

float wrapAngle(float a) noexcept
{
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

/*
 * 符号は単なる倍率ではなく回転軸方向を定義するので±1だけ認める。
 * verified相当の校正フラグは外部から渡される契約であり、
 * 実機エンコーダのゼロ点・多回転の正しさをここで認定しない。
 */
bool validMotorMap(const LegMotorTransform& map) noexcept
{
    if (!map.calibrated ||
        !std::isfinite(map.drivingTeeth) || !std::isfinite(map.drivenTeeth) ||
        map.drivingTeeth <= 0.0f || map.drivenTeeth <= 0.0f) {
        return false;
    }
    for (unsigned i = 0; i < 2; ++i) {
        if (!std::isfinite(map.motorZeroRad[i]) ||
            !std::isfinite(map.jointOffsetRad[i]) ||
            (map.direction[i] != 1.0f && map.direction[i] != -1.0f)) {
            return false;
        }
    }
    return true;
}

// 校正済みmap/ratioを前提とする単軸変換。範囲判定と順運動学で同一式を使う。
float jointAngle(const LegMotorTransform& map, unsigned axis,
                 float ratio, float motorAngleRad) noexcept
{
    return ratio * map.direction[axis] * (motorAngleRad - map.motorZeroRad[axis]) +
           map.jointOffsetRad[axis];
}

/* 負長・ゼロ長・無効な特異閾値を早期拒否し、未確定CAD値を補完しない。 */
bool validGeometry(const LegFixtureGeometry& g) noexcept
{
    return std::isfinite(g.baseSpanM) &&
           std::isfinite(g.firstCrankM) && std::isfinite(g.secondCrankM) &&
           std::isfinite(g.firstRodM) && std::isfinite(g.secondRodM) &&
           std::isfinite(g.minCrossSine) &&
           std::isfinite(g.minLegLengthM) &&
           g.baseSpanM > 0.0f && g.firstCrankM > 0.0f &&
           g.secondCrankM > 0.0f && g.firstRodM > 0.0f &&
           g.secondRodM > 0.0f && g.minCrossSine > 0.0f &&
           g.minCrossSine < 1.0f && g.minLegLengthM > 0.0f;
}

LegSolveError forwardCore(const LegFixtureGeometry& g,
                          const LegJointState& joint, LegEstimate& out) noexcept
{
    out = {};
    if (!finitePair(joint.angleRad) || !finitePair(joint.velocityRadS)) {
        return LegSolveError::InvalidGeometry;
    }

    /*
     * 数学fixtureの平面内座標：左固定軸A=(0,0)、右固定軸B=(base_span,0)。
     * 入力角q0,q1からクランク先端E,Fを求める。E,Fを中心とした2円の
     * 交点Pを「仮想足先」と仮定するが、実機六節リンクの接続ではない。
     * 入力角を2π周期へ正規化し、大角入力で三角関数の誤差を増やさない。
     */
    const float q0 = wrapAngle(joint.angleRad[0]);
    const float q1 = wrapAngle(joint.angleRad[1]);
    const float crank0_x = g.firstCrankM * std::cos(q0);
    const float crank0_y = g.firstCrankM * std::sin(q0);
    const float crank1_x = g.secondCrankM * std::cos(q1);
    const float crank1_y = g.secondCrankM * std::sin(q1);
    const float ex = crank0_x;
    const float ey = crank0_y;
    const float fx = g.baseSpanM + crank1_x;
    const float fy = crank1_y;
    const float dx = fx - ex;
    const float dy = fy - ey;
    const float d_sq = dx * dx + dy * dy;
    const float d = std::sqrt(d_sq);
    if (!std::isfinite(d) || d <= 0.0f) {
        return LegSolveError::Singular;
    }
    const float left = g.firstRodM;
    const float right = g.secondRodM;
    /* 2円の交差可能条件：|left-right| <= |F-E| <= left+right。
     * 交点が存在しない場合は近傍へ勝手に丸めず到達不能を返す。 */
    const float reach_max = left + right;
    const float reach_min = std::fabs(left - right);
    if (d > reach_max || d < reach_min) {
        return LegSolveError::Unreachable;
    }

    /*
     * EからEF方向への射影長aと垂直距離hを円の幾何から算出。
     * P = E + a*unit(EF) ± h*perp(unit(EF))。branchの±は組立分岐で、
     * 同じ角度で別の脚姿勢を取り得るため自動切替をしない。
     */
    const float inv_d = 1.0f / d;
    const float projection = (left * left - right * right + d_sq) * (0.5f * inv_d);
    float height_sq = left * left - projection * projection;
    if (!std::isfinite(height_sq)) {
        return LegSolveError::InvalidGeometry;
    }
    /*
     * h^2がわずかに負になる浮動小数点丸めだけをepsで吸収する。
     * 2円が接する幾何は特異なので、後段で外積により必ず拒否する。
     * epsは数学fixtureの数値許容差であり、実機の安全しきい値ではない。
     */
    const float eps = 16.0f * 1.1920928955078125e-7f * (left * left + right * right);
    if (height_sq < -eps) {
        return LegSolveError::Unreachable;
    }
    height_sq = std::max(0.0f, height_sq);
    const float h = std::sqrt(height_sq);
    const float ux = dx * inv_d;
    const float uy = dy * inv_d;
    const float side = static_cast<float>(g.branch);
    const float px = ex + projection * ux + side * h * (-uy);
    const float py = ey + projection * uy + side * h * ux;
    const float c0x = px - ex;
    const float c0y = py - ey;
    const float c1x = px - fx;
    const float c1y = py - fy;
    /*
     * 拘束勾配(PE,PF)を行とする2×2行列の行列式。
     * 2本の先端ロッドがほぼ平行なときdet→0となり逆行列が発散する。
     * |det|/(left*right)=|sin(ロッド間角)|で条件を判定し、特異を拒否する。
     */
    const float determinant = c0x * c1y - c0y * c1x;
    const float rod_prod = left * right;
    if (!std::isfinite(determinant) || !std::isfinite(rod_prod) ||
        std::fabs(determinant) < g.minCrossSine * rod_prod) {
        return LegSolveError::Singular;
    }
    const float inv_det = 1.0f / determinant;
    if (!std::isfinite(inv_det)) {
        return LegSolveError::Singular;
    }

    /* 脚原点は固定軸A,Bの中点。実際の機体座標系との対応は未確定。
     * 仮想脚長0では角度の微分が定義できないため別途拒否する。 */
    const float leg_x = px - g.baseSpanM * 0.5f;
    const float leg_y = py;
    const float length_sq = leg_x * leg_x + leg_y * leg_y;
    const float length = std::sqrt(length_sq);
    if (!std::isfinite(length) || length < g.minLegLengthM) {
        return LegSolveError::Singular;
    }
    /*
     * 円拘束 |P-E|^2=left^2 と |P-F|^2=right^2 を入力角で陰関数微分する。
     * 既に計算済みのクランク先端ベクトル(crank0, crank1)を再利用し三角関数の再呼出しを省く。
     */
    const float rhs0 = c0x * (-crank0_y) + c0y * crank0_x;
    const float rhs1 = c1x * (-crank1_y) + c1y * crank1_x;
    const float jpx[2] = {rhs0 * c1y * inv_det, -c0y * rhs1 * inv_det};
    const float jpy[2] = {-rhs0 * c1x * inv_det, c0x * rhs1 * inv_det};

    LegEstimate value{};
    value.footXM = leg_x;
    value.footYM = leg_y;
    value.lengthM = length;
    /* θ=atan2(脚x,-脚y)と定めることで数学fixtureでは下向きが0。
     * 実機のpitch軸・符号・ゼロ姿勢と一致するかはCAD校正が必要。 */
    value.thetaBodyRad = std::atan2(leg_x, -leg_y);
    const float inv_length = 1.0f / length;
    const float inv_length_sq = inv_length * inv_length;
    /*
     * dL/dq=(x*dPx/dq+y*dPy/dq)/L。
     * dθ/dq=(x*dPy/dq-y*dPx/dq)/L^2（atan2(x,-y)の微分）。
     * 2軸の速度は同じ解析Jとの積で求め、有限差分はテスト側でのみ使用。
     */
    for (unsigned i = 0; i < 2; ++i) {
        value.lengthJacobianM[i] =
            (leg_x * jpx[i] + leg_y * jpy[i]) * inv_length;
        value.thetaJacobian[i] =
            (leg_x * jpy[i] - leg_y * jpx[i]) * inv_length_sq;
        value.lengthRateMps += value.lengthJacobianM[i] * joint.velocityRadS[i];
        value.thetaRateRadS += value.thetaJacobian[i] * joint.velocityRadS[i];
    }
    if (!std::isfinite(value.footXM) || !std::isfinite(value.footYM) ||
        !std::isfinite(value.lengthM) || !std::isfinite(value.thetaBodyRad) ||
        !std::isfinite(value.lengthRateMps) || !std::isfinite(value.thetaRateRadS) ||
        !finitePair(value.lengthJacobianM) ||
        !finitePair(value.thetaJacobian)) {
        return LegSolveError::InvalidGeometry;
    }
    out = value;
    return LegSolveError::None;
}

// CAD候補の同軸・二つの平行四辺形拘束。0.22mの二ベクトルの和から
// 脚長=0.44cosδ、脚角=平均角、Jはその解析微分。原点・符号・分岐は要校正。
// 200〜400mm相当の差角範囲は評価域であり、物理安全限界ではない。
LegSolveError forwardCadCandidate(const LegJointState& joint, LegEstimate& out) noexcept
{
    out = {};
    if (!finitePair(joint.angleRad) || !finitePair(joint.velocityRadS))
        return LegSolveError::InvalidGeometry;
    const float a=joint.angleRad[0], b=joint.angleRad[1];
    // 多回転や別組立分岐を周期正規化で同一視しない。
    if (std::fabs(a)>kPi || std::fabs(b)>kPi)
        return LegSolveError::Unreachable;
    const float delta=0.5f*(a-b);
    constexpr float minDelta=0.4296996661514246f; // acos(400/440)
    constexpr float maxDelta=1.0989344895152547f; // acos(200/440)
    if (delta<minDelta || delta>maxDelta)
        return LegSolveError::Unreachable;
    LegEstimate value{};
    value.thetaBodyRad=0.5f*(a+b);
    value.lengthM=0.44f*std::cos(delta);
    const float dl=0.22f*std::sin(delta);
    value.lengthJacobianM={-dl,dl};
    value.thetaJacobian={0.5f,0.5f};
    // 同じJを速度とVMCに用いる。有限差分や円交点は不要。
    value.lengthRateMps=-dl*joint.velocityRadS[0]+dl*joint.velocityRadS[1];
    value.thetaRateRadS=0.5f*joint.velocityRadS[0]+0.5f*joint.velocityRadS[1];
    value.footXM=value.lengthM*std::sin(value.thetaBodyRad);
    value.footYM=-value.lengthM*std::cos(value.thetaBodyRad);
    if (!std::isfinite(value.lengthRateMps) || !std::isfinite(value.thetaRateRadS))
        return LegSolveError::InvalidGeometry;
    out=value;
    return LegSolveError::None;
}

} // namespace

bool LegKinematics::validCalibration(const LegMotorTransform& map) noexcept
{
    if (!validMotorMap(map)) return false;
    const float ratio = map.drivingTeeth / map.drivenTeeth;
    return std::isfinite(ratio) && ratio > 0.0f;
}

std::optional<float> LegKinematics::motorAngleToJoint(const LegMotorTransform& map,
                                                      unsigned axis, float angleRad) noexcept
{
    // 関節範囲の独立評価に相方の観測や速度を要求しない。
    // 校正自体の妥当性と未正規化角の有限性は既存の変換と同じ条件。
    if (axis >= 2 || !validCalibration(map) || !std::isfinite(angleRad)) {
        return std::nullopt;
    }
    const float q = jointAngle(map, axis, map.drivingTeeth / map.drivenTeeth, angleRad);
    if (!std::isfinite(q)) return std::nullopt;
    return q;
}

bool LegKinematics::motorToJoint(const LegMotorTransform& map,
                                 const std::array<float, 2>& motor_angle_rad,
                                 const std::array<float, 2>& motor_rate_rad_s,
                                 LegJointState& joint) noexcept
{
    joint = {};
    if (!validMotorMap(map) || !finitePair(motor_angle_rad) ||
        !finitePair(motor_rate_rad_s)) {
        return false;
    }
    /* 外部伝達比は入力軸の角変位倍率。原点差と符号は軸ごとに適用する。
     * 差動速度には原点オフセットが寄与しない点に注意する。 */
    const float ratio = map.drivingTeeth / map.drivenTeeth;
    if (!std::isfinite(ratio) || ratio <= 0.0f) {
        return false;
    }
    for (unsigned i = 0; i < 2; ++i) {
        const float scale = ratio * map.direction[i];
        const float q = jointAngle(map, i, ratio, motor_angle_rad[i]);
        const float qdot = scale * motor_rate_rad_s[i];
        if (!std::isfinite(q) || !std::isfinite(qdot)) {
            /* 途中の片軸だけ成功した状態を下流へ流さない。 */
            joint = {};
            return false;
        }
        joint.angleRad[i] = q;
        joint.velocityRadS[i] = qdot;
    }
    return true;
}

bool LegKinematics::validFixtureGeometry(const LegFixtureGeometry& g) noexcept
{
    return validGeometry(g) && (g.branch == -1 || g.branch == 1);
}

bool LegKinematics::validMathGeometry(const LegKinematicsConfig& config) noexcept
{
    switch (config.model) {
    case LegGeometryModel::Fixture: return validFixtureGeometry(config.fixture);
    case LegGeometryModel::CadSixbarCandidate: return true; // 固定候補の数学形式のみ
    }
    return false;
}

LegSolveError LegKinematics::forwardConfiguredPrevalidated(const LegKinematicsConfig& config,
    const LegJointState& joint, LegEstimate& out) noexcept
{
    switch (config.model) {
    case LegGeometryModel::Fixture: return forwardCore(config.fixture,joint,out);
    case LegGeometryModel::CadSixbarCandidate: return forwardCadCandidate(joint,out);
    }
    out={};
    return LegSolveError::InvalidGeometry;
}

LegSolveError LegKinematics::forward(const LegFixtureGeometry& g,
                                     const LegJointState& joint, LegEstimate& out) noexcept
{
    out = {};
    if (!validFixtureGeometry(g)) {
        return LegSolveError::InvalidGeometry;
    }
    return forwardCore(g, joint, out);
}

LegSolveError LegKinematics::forwardPrevalidated(const LegFixtureGeometry& g,
                                                 const LegJointState& joint,
                                                 LegEstimate& out) noexcept
{
    return forwardCore(g, joint, out);
}

bool LegKinematics::virtualToJointTorque(const LegEstimate& state, float axialForceN,
                                         float pitchTorqueNm, std::array<float, 2>& torque) noexcept
{
    torque = {};
    if (!std::isfinite(axialForceN) || !std::isfinite(pitchTorqueNm) ||
        !finitePair(state.lengthJacobianM) ||
        !finitePair(state.thetaJacobian)) {
        return false;
    }
    /* 仮想仕事の保存：τ_joint=J^T*[軸力, 仮想脚トルク]。
     * 実アクチュエータの上限、ガスシリンダ補償、摩擦は含まない。 */
    for (unsigned i = 0; i < 2; ++i) {
        const float value = axialForceN * state.lengthJacobianM[i] +
                            pitchTorqueNm * state.thetaJacobian[i];
        if (!std::isfinite(value)) {
            torque = {};
            return false;
        }
        torque[i] = value;
    }
    return true;
}

bool LegKinematics::jointToIdealMotorTorque(const LegMotorTransform& map,
                                            const std::array<float, 2>& joint_torque,
                                            std::array<float, 2>& motor_torque) noexcept
{
    motor_torque = {};
    if (!validMotorMap(map) || !finitePair(joint_torque)) {
        return false;
    }
    /* 理想歯車の入力仕事率保存：τ_motor = τ_joint * dq_joint/dq_motor。
     * 効率・バックラッシュは仮定していないため、安全なトルク指令ではない。 */
    const float ratio = map.drivingTeeth / map.drivenTeeth;
    for (unsigned i = 0; i < 2; ++i) {
        const float value = joint_torque[i] * map.direction[i] * ratio;
        if (!std::isfinite(value)) {
            motor_torque = {};
            return false;
        }
        motor_torque[i] = value;
    }
    return true;
}

LegSolveResult LegKinematics::solve(const LegKinematicsConfig& config,
                                    const std::array<float, 2>& angleRad,
                                    const std::array<float, 2>& velocityRadS) noexcept
{
    LegJointState joint{};
    // 校正不成立時は生のモータ角を代用しない。
    if (!motorToJoint(config.motor, angleRad, velocityRadS, joint)) {
        return {std::nullopt, LegSolveError::InvalidCalibration};
    }
    LegEstimate result{};
    if (!validMathGeometry(config)) return {std::nullopt, LegSolveError::InvalidGeometry};
    const auto error = forwardConfiguredPrevalidated(config, joint, result);
    if (error != LegSolveError::None) return {std::nullopt, error};
    return {result, LegSolveError::None};
}

} // namespace balancing
