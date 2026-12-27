#pragma once

#include "balancing/app/MotorService.hpp"
#include "balancing/control/estimator/LegKinematics.hpp"
#include "balancing/control/estimator/WheelOdometry.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <variant>

namespace balancing {

/** @brief 外部の姿勢フィルタが確定した機体姿勢と観測鮮度。
 *  @note valid/freshは上流の静止校正・新規測定判定に従う。
 *  @spec{CTRL-EST-001}
 */
struct ImuAttitude {
    std::uint64_t receivedAtUs{0};
    float pitchRad{0.0f};
    float rollRad{0.0f};
    float pitchRateRadS{0.0f};
    float rollRateRadS{0.0f};
    float yawRateRadS{0.0f};
    bool valid{false};
    bool fresh{false};
};

/** @brief 制御周期先頭で固定したIMUとCAN6軸の入力。
 *  @spec{CTRL-EST-001}
 */
struct StateEstimatorInput {
    ImuAttitude imu{};
    MotorFeedbackSnapshot motors{};
};

struct BodyState {
    float pitchRad;
    float rollRad;
    float pitchRateRadS;
    float rollRateRadS;
    float yawRateRadS;
};

struct ChassisState {
    float positionM;
    float velocityMps;
};

struct LegState {
    LegEstimate mechanism;
    float thetaVerticalRad; // 世界鉛直下向き0、前方正。機体相対θ−Pitch
    float thetaVerticalRateRadS; // 同じ座標での角速度（機体相対θdot−Pitch rate）
};

struct WheelState {
    WheelMotion motion;
};

/** @brief 1つの周期の入力から得た、読み取り専用の数学的な制御状態。
 *  @warning fixtureOnlyは起動固定の用途。Physicalの結果も駆動許可・機構安全証明ではない。
 *  @spec{CTRL-EST-001}
 */
struct ControlSnapshot {
    std::uint64_t sampledAtUs;
    std::chrono::microseconds elapsed;
    std::uint64_t imuReceivedAtUs;
    std::array<std::uint64_t, 4> rs06ReceivedAtUs;
    std::array<std::uint64_t, 2> wheelReceivedAtUs;
    BodyState body;
    ChassisState chassis;
    std::array<LegState, 2> legs;
    std::array<WheelState, 2> wheels;
    bool fixtureOnly{true};
};

enum class StateEstimateError : std::uint8_t {
    InvalidPeriod,
    ImuUnavailable,
    InvalidImu,
    LegFeedbackUnavailable,
    LeftLegUnsolved,
    RightLegUnsolved,
    WheelFeedbackUnavailable,
};

/** @brief 機構入力軸の可動範囲 [rad]。左A/B・右A/Bの順に設定する。
 * @note 多回転を含む校正済み関節角と同じ座標。余裕を含む実機範囲は別途承認する。
 * @spec{BEHAV-001}
 */
struct JointRange {
    float lowerRad{};
    float upperRad{};
    bool verified{false};
};

/** @brief 関節範囲の評価結果。Withinは衝突なし・非ゼロ駆動許可を意味しない。
 * @spec{BEHAV-001}
 */
enum class JointRangeResult : std::uint8_t { NotConfigured, Unverified, Within, Outside };

/** @brief 起動時に固定する計算の用途。物理用途の選択は駆動許可ではない。
 * @spec{CTRL-EST-001}
 */
enum class ControlDomain : std::uint8_t { Fixture, Physical };

/** @brief 独立機構安全の保守的な4軸運動包絡。
 * @note jointRangesの直積全体（左右の相互干渉を含む）が衝突なしと確認され、
 *       指定速度以下の最悪条件で観測誤差・受信遅延・検出から物理停止までの
 *       最大絶対移動量がstopTravelRad以内と実機で確認された場合だけverifiedとする。
 *       既定値や数学上の可解範囲から認定しない。
 * @spec{BEHAV-001}
 */
struct MechanismEnvelope {
    std::array<float,4> stopTravelRad{}; ///< 機構入力軸 [rad]、両方向の最悪余裕
    std::array<float,4> maxJointSpeedRadS{}; ///< 上記移動量の成立速度 [rad/s]
    std::uint64_t maxObservationAgeUs{}; ///< 上記移動量の成立する観測期限
    bool verified{};
};

/** @brief 転倒保護の暫定角度 30° [rad]。実測根拠のない仮値で、実機の転倒・制動余裕から見直す。
 * @spec{BOARD-F446-001}
 */
inline constexpr float kProvisionalAttitudeLimitRad=0.52359878f;

/** @brief BALANCING中の機体姿勢の保護限界。水平基準の絶対角 [rad]。
 * @note 数値は暫定値を既定とし、採用はverifiedで明示する。実機用途では採用が必須。
 *       初期姿勢のARM拒否には使わない（MOTOR-151）。
 * @spec{BOARD-F446-001}
 * @spec{BEHAV-001}
 */
struct AttitudeLimit {
    float maxAbsPitchRad{kProvisionalAttitudeLimitRad};
    float maxAbsRollRad{kProvisionalAttitudeLimitRad};
    bool verified{};
};

struct StateEstimatorConfig {
    std::array<LegKinematicsConfig, 2> legs{};
    std::array<WheelOdometryConfig, 2> wheels{};
    std::optional<std::array<JointRange, 4>> jointRanges{}; ///< 未設定時は範囲判定なし。実機許可とは別
    MechanismEnvelope mechanism{};
    AttitudeLimit attitude{}; ///< 未採用の数学fixtureでは判定しない。実機用途では必須
};

/** @brief 500 Hz周期に固定したIMU姿勢、RS06脚4軸、C620車輪2軸を結合する。
 *  @note 受信・センサ新規性は上流で判定。EstimatorはHAL/CAN送信をしない。
 *  @warning Physicalは照合済み六節幾何が両脚必要。数学fixtureの幾何を昇格させない。
 *  @spec{CTRL-EST-001}
 */
class StateEstimator final {
public:
    /** @brief 検証状態が明示された脚・車輪の設定を構築時に固定する。
     *  @param[in] config 左右脚と車輪の独立した変換・幾何設定。
     *  @param[in] domain 起動固定の用途。既定は数学fixture。
     *  @spec{CTRL-EST-001}
     */
    explicit StateEstimator(const StateEstimatorConfig& config,
                            ControlDomain domain=ControlDomain::Fixture) noexcept;

    /** @brief 一周期の同じ観測時刻から制御スナップショットを作る。
     *  @param[in] input MotorServiceと姿勢フィルタの最新コピー。
     *  @param[in] elapsed Applicationが単調時計から求めた周期間隔。
     *  @return 成功時ControlSnapshot、欠損・不成立時は部位別の失敗理由。
     *  @note 入力不成立の周期は部分的なControlSnapshotを返さない。
     *  @spec{CTRL-EST-001}
     */
    std::variant<ControlSnapshot, StateEstimateError>
    update(const StateEstimatorInput& input, std::chrono::microseconds elapsed) noexcept;

    /** @brief 同一周期のRS06観測を校正済み機構入力角へ変換し4関節の範囲を評価する。
     * @param motors 周期時刻・4軸の受信時刻・鮮度を含む固定観測。
     * @return 確認できた範囲外があればOutside、全4軸の範囲内が確認できればWithin、
     *         設定なしはNotConfigured、設定ありで確認不能ならUnverified。
     *         区間は設定した上下端を含む数学的な範囲。角度観測は軸ごとに独立評価する。
     * @warning 現在角のみの評価。衝突・停止余裕・機構形状・姿勢の安全性は証明しない。
     *          MechanismSafety::Safeへの変換やARM許可は行わない。
     * @spec{BEHAV-001}
     * @spec{CTRL-EST-001}
     */
    JointRangeResult checkJointRanges(const MotorFeedbackSnapshot& motors) const noexcept;

    /** @brief 現在の生関節観測から独立した機構安全包絡を検査。
     * @param motors 現周期の受信時刻・鮮度と4軸の角度/速度。
     * @return 既知の逸脱はUnsafe、設定・観測不成立はUnverified、全条件成立のみSafe。
     * @warning LQR、脚長、機体姿勢に依存しない。物理非常停止・電源安全は別。
     * @spec{BEHAV-001}
     */
    MechanismSafety checkMechanismSafety(const MotorFeedbackSnapshot& motors) const noexcept;
    /** @brief 起動時に実機包絡設定の形式が成立したか。実測の証明ではない。
     * @spec{BEHAV-001}
     */
    bool hasMechanismEnvelope() const noexcept { return mechanismValid_; }
    /** @brief 姿勢保護の設定が用途に対して成立しているか。現在の姿勢は評価しない。
     * @return 採用済みなら数値の形式、未採用なら数学fixtureに限りtrue。
     * @spec{BOARD-F446-001}
     */
    bool attitudeLimitConfigured() const noexcept;
    /** @brief 採用済みの保護限界を超えたか。限界ちょうどは範囲内。
     * @warning 判定結果だけを返す。適用はBALANCING中に限り、ARM条件へ使わない。
     * @spec{BOARD-F446-001}
     * @spec{BEHAV-001}
     */
    bool attitudeLimitExceeded(const BodyState& body) const noexcept;
    /** @brief 起動固定の用途。 @spec{CTRL-EST-001} */
    bool isPhysical() const noexcept { return domain_==ControlDomain::Physical; }

    /** @brief MotorServiceの明示原点再設定と同期して次世代を待つ。
     *  @pre DISARMED、旧RXキュー排除、MotorService::resetWheelReference()成功済み。
     *  @note 通常のARM/DISARMでは呼ばない。IMU姿勢フィルタ自体のresetは上流担当。
     *  @spec{CTRL-EST-001}
     */
    void reset() noexcept;
    /** @brief 受信側と照合する原点世代。校正未成立・更新余裕なしなら空。
     * @spec{CTRL-EST-001}
     */
    std::optional<std::uint64_t> resettableWheelGeneration() const noexcept
    { return odometry_.resettableGeneration(); }

private:
    struct CachedJointAngle {
        std::uint64_t sampledAtUs{0};
        std::uint64_t receivedAtUs{0};
        float motorAngleRad{0.0f};
        float jointAngleRad{0.0f};
        bool valid{false};
    };

    StateEstimatorConfig config_;
    ControlDomain domain_;
    WheelOdometry odometry_;
    std::array<bool, 2> legCalibValid_{};
    std::array<bool, 2> legGeomValid_{};
    std::array<std::array<float, 2>, 2> legScale_{};
    std::array<bool, 4> jointRangeValid_{};
    bool mechanismValid_{};
    std::array<CachedJointAngle, 4> lastJointCache_{};
};

} // namespace balancing
