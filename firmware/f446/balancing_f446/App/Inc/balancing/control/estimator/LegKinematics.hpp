#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace balancing {

/** @brief RS06モータ軸から平面2入力の機構入力軸への校正。
 *  @note 歯数、方向、ゼロ点は左右各脚で独立。実機未測定値を自動補完しない。
 *  @spec{CTRL-EST-001}
 */
struct LegMotorTransform {
    std::array<float, 2> motorZeroRad{};
    std::array<float, 2> jointOffsetRad{};
    std::array<float, 2> direction{};
    float drivingTeeth{0.0f};
    float drivenTeeth{0.0f};
    bool calibrated{false};
};

/** @brief 閉リンクの数学fixture。実機六節リンクCADの幾何ではない。
 *  @spec{CTRL-EST-001}
 */
struct LegFixtureGeometry {
    float baseSpanM{0.0f};
    float firstCrankM{0.0f};
    float secondCrankM{0.0f};
    float firstRodM{0.0f};
    float secondRodM{0.0f};
    float minCrossSine{0.0f};
    float minLegLengthM{0.0f};
    int branch{0}; // -1 or +1。組立分岐は計算中に自動変更しない。
};

/** @brief 起動時に固定する数学モデル。CAD候補は物理認定とは別。
 * @spec{CTRL-EST-001}
 */
enum class LegGeometryModel : std::uint8_t { Fixture, CadSixbarCandidate };

struct LegKinematicsConfig {
    LegMotorTransform motor{};
    LegFixtureGeometry fixture{};
    LegGeometryModel model{LegGeometryModel::Fixture}; ///< 既存動作を既定に維持
    bool geometryVerified{false}; ///< 実機CAD・組立分岐・座標の照合結果。数学fixtureには適用しない
};

struct LegEstimate {
    float lengthM{0.0f};
    float thetaBodyRad{0.0f};
    float lengthRateMps{0.0f};
    float thetaRateRadS{0.0f};
    std::array<float, 2> lengthJacobianM{};
    std::array<float, 2> thetaJacobian{};
    float footXM{}; // 固定軸中点から機体+X（前方）
    float footYM{}; // 固定軸中点からの上向き位置
};

enum class LegSolveError : std::uint8_t {
    None,
    InvalidCalibration,
    InvalidGeometry,
    Unreachable,
    Singular,
};

struct LegSolveResult {
    std::optional<LegEstimate> state{};
    LegSolveError error{LegSolveError::None};
};

/** @brief 2入力機構軸の角度と速度（SI、モータ側ではない）。 */
struct LegJointState {
    std::array<float,2> angleRad{};
    std::array<float,2> velocityRadS{};
};

/** @brief 二つのRS06軸角から閉リンクの脚長・角度・ヤコビアンを解く数学境界。
 *  @warning 人工幾何とCAD候補を選択できるが、実機のリンク構成・原点・符号
 *           が照合されるまで、制御出力を許可するモデルではない。
 *  @spec{CTRL-EST-001}
 */
class LegKinematics final {
public:
    /** @brief モータ角・速度を機構入力角へ変換し、指定された分岐で解く。
     *  @param[in] config 機構比・原点・分岐を固定した数学fixture。
     *  @param[in] angleRad 片脚のモータA・Bの角度 [rad]。
     *  @param[in] velocityRadS 片脚のモータA・Bの角速度 [rad/s]。
     *  @return 成立した脚の状態、または校正・到達性・特異性のエラー。
     *  @spec{CTRL-EST-001}
     */
    static LegSolveResult solve(const LegKinematicsConfig& config,
                                const std::array<float, 2>& angleRad,
                                const std::array<float, 2>& velocityRadS) noexcept;

    /** @brief 校正の形式検査。実機原点の正しさは証明しない。
     * @spec{CTRL-EST-001}
     */
    static bool validCalibration(const LegMotorTransform&) noexcept;
    /** @brief 数学幾何の形式検査。到達性や実機CADとは別。
     * @spec{CTRL-EST-001}
     */
    static bool validFixtureGeometry(const LegFixtureGeometry&) noexcept;

    /** @brief 選択された数学モデルの形式検査。物理認定・ARM許可ではない。
     * @spec{CTRL-EST-001}
     */
    static bool validMathGeometry(const LegKinematicsConfig&) noexcept;

    /** @brief 構築時検査済みのモデルで脚長・角度・速度・Jを計算。
     * @pre validMathGeometry()が成功し、設定が固定されている。
     * @param config 選択モデル。CAD候補の入力角は下向き0、連続した正の差角分岐。
     * @param joint 機構軸角・速度 [rad, rad/s]。
     * @param out 結果。失敗時ゼロ。別モデルへのfallbackなし。
     * @warning どのモデルも数学fixtureであり、実機駆動を許可しない。
     * @spec{CTRL-EST-001}
     */
    static LegSolveError forwardConfiguredPrevalidated(const LegKinematicsConfig& config,
                                const LegJointState& joint, LegEstimate& out) noexcept;

    /** @brief 校正済み機構入力角を単軸で求める（速度や相方の観測は不要）。
     * @param map 片脚の校正設定。両軸設定の形式検査を維持する。
     * @param axis 片脚内のA=0、B=1。
     * @param angleRad モータ軸角 [rad]。
     * @return 機構入力角 [rad]。無効な校正・角度・軸は空。2π正規化しない。
     * @spec{CTRL-EST-001}
     */
    static std::optional<float> motorAngleToJoint(const LegMotorTransform& map,
                                                  unsigned axis, float angleRad) noexcept;

    /** @brief 校正済み歯数比・原点・方向を適用。失敗時は両軸ゼロ。
     * @spec{CTRL-EST-001}
     */
    static bool motorToJoint(const LegMotorTransform& map,
                             const std::array<float,2>& angleRad,
                             const std::array<float,2>& velocityRadS,
                             LegJointState& joint) noexcept;

    /** @brief 指定分岐の円交点と解析ヤコビアンを計算。失敗時はゼロ。
     * @spec{CTRL-EST-001}
     */
    static LegSolveError forward(const LegFixtureGeometry& geometry,
                                 const LegJointState& joint, LegEstimate& out) noexcept;

    /** @brief 構築時検査済みの幾何に対する順運動学（制御周期用）。
     * @spec{CTRL-EST-001}
     */
    static LegSolveError forwardPrevalidated(const LegFixtureGeometry& geometry,
                                             const LegJointState& joint, LegEstimate& out) noexcept;

    /** @brief 仮想仕事 J^T により軸力[N]と脚角トルク[Nm]を機構軸へ変換。
     * @spec{CTRL-EST-001}
     * @warning 摩擦・ガスシリンダ・モータ上限は別層。
     */
    static bool virtualToJointTorque(const LegEstimate& state,float axialForceN,
                                     float pitchTorqueNm,std::array<float,2>& torqueNm) noexcept;

    /** @brief 理想歯車の仕事率保存。実機効率や電流制限の保証ではない。
     * @spec{CTRL-EST-001}
     */
    static bool jointToIdealMotorTorque(const LegMotorTransform& map,
                                        const std::array<float,2>& jointTorqueNm,
                                        std::array<float,2>& motorTorqueNm) noexcept;
};

} // namespace balancing
