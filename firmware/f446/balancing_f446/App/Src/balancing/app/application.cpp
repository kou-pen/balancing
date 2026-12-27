#include "balancing_app_bridge.h"
#include "balancing/app/ApplicationObservation.hpp"
#include "balancing/app/F446RuntimeConfig.hpp"
#ifdef BALANCING_F446_USB_BENCH
#include "balancing/app/BenchResetHold.hpp"
#if defined(__arm__) || defined(__thumb__)
#include "main.h"
#endif
#endif
#include "balancing/device/ImuObservation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

/*
 * CubeMX生成main.cからはC ABIのみを公開する。C++のApplicationは
 * HALから独立した入口を保持し、初期化前や実機パラメータ未検証時には
 * いかなるモータ送信・ARM処理も開始しない。
 */
namespace balancing {
namespace {
using Issue=ArmReadinessIssue;
constexpr auto missingCan=Issue::Rs06Mapping|Issue::LeftWheelContinuity|
    Issue::RightWheelContinuity|Issue::Can2NotConfigured;
constexpr auto missingObservation=Issue::NoCycleObservation|Issue::ImuUnavailable|
    Issue::MotorsUnavailable|Issue::PowerUnavailable|Issue::EstimateUnavailable|
    Issue::MechanismUnverified;

void require(Issue& issues,bool valid,Issue reason) noexcept
{
    if (!valid) issues=issues|reason;
}
}

ArmReadinessIssue inspectArmConfiguration(const DriveControlConfig& cfg,bool physicalPathBound) noexcept
{
    // 固定設定の検査と実際の出力結合を区別する。fixtureには物理経路なし。
    auto issues=physicalPathBound && cfg.domain==ControlDomain::Physical
        ? Issue::None : Issue::DrivePathUnavailable;
    require(issues,cfg.arm.verified && cfg.arm.durationUs!=0,Issue::ArmDeadline);
    for (unsigned i=0;i<2;++i) {
        require(issues,LegKinematics::validCalibration(cfg.estimator.legs[i].motor),
                i==0?Issue::LeftLegCalibration:Issue::RightLegCalibration);
        // 実機用途は両脚の六節幾何の照合を別途要求する。旧fixtureの形式合格で代用しない。
        const auto& leg=cfg.estimator.legs[i];
        const bool geometryOk=cfg.domain==ControlDomain::Physical
            ? leg.model==LegGeometryModel::CadSixbarCandidate && leg.geometryVerified && LegKinematics::validMathGeometry(leg)
            : leg.model==LegGeometryModel::Fixture && LegKinematics::validFixtureGeometry(leg.fixture);
        require(issues,geometryOk,
                i==0?Issue::LeftLegGeometry:Issue::RightLegGeometry);
        require(issues,WheelOdometry::validConfig(cfg.estimator.wheels[i]),
                i==0?Issue::LeftWheelCalibration:Issue::RightWheelCalibration);
    }
    if (cfg.estimator.jointRanges) {
        for (std::size_t axis=0;axis<cfg.estimator.jointRanges->size();++axis) {
            const auto& range=(*cfg.estimator.jointRanges)[axis];
            const bool validRange=range.verified &&
                std::isfinite(range.lowerRad) && std::isfinite(range.upperRad) &&
                range.lowerRad<range.upperRad;
            require(issues,validRange,
                    axis<2 ? Issue::LeftLegCalibration : Issue::RightLegCalibration);
        }
    }
    // 既存の数学関数を局所値で検査。ゼロ誤差で数値の形式を確認するだけで、
    // 実機ゲインや可動範囲を認定しない。実行中のPI積分器には触れない。
    LqrTorque lqr{};
    require(issues,balance_math::computeLqr(cfg.controller.lqr,{},{},lqr),Issue::Lqr);
    LegPdOutput leg{};
    require(issues,balance_math::computeLegSupport({1.0f,0.0f,true},cfg.controller.legPd,
                  {1.0f,1.0f,0,0,0,0},leg),Issue::LegPd);
    YawPiState state{};YawPiOutput yaw{};
    require(issues,balance_math::stepYaw(state,cfg.controller.yawPi,{0,0,0.002f,0,true},yaw),Issue::YawPi);
    WheelAllocation wheels{};
    require(issues,balance_math::allocateWheels(0,0,cfg.controller.wheelTorqueLimitNm[0],
                    cfg.controller.wheelTorqueLimitNm[1],wheels),Issue::WheelTorqueLimits);
    constexpr std::array<Issue,4> rsIssues{Issue::LeftLegAConversion,Issue::LeftLegBConversion,
        Issue::RightLegAConversion,Issue::RightLegBConversion};
    for (unsigned i=0;i<4;++i) {
        const auto& axis=cfg.converter.rs06[i];
        const auto& map=cfg.estimator.legs[i/2].motor;
        const float ratio=map.drivenTeeth/map.drivingTeeth;
        const bool consistent=!LegKinematics::validCalibration(map) ||
            (axis.motorDirection==map.direction[i%2] &&
             std::fabs(axis.motorRevsPerJointRev-ratio)
                <= 1e-5f*std::max(axis.motorRevsPerJointRev,ratio));
        require(issues,MotorCommand::valid(axis) && consistent,rsIssues[i]);
    }
    for (unsigned i=0;i<2;++i) {
        const auto& axis=cfg.converter.c620[i];
        const auto& map=cfg.estimator.wheels[i];
        const auto valid=MotorCommand::valid(axis);
        require(issues,valid && (!WheelOdometry::validConfig(map) || axis.currentDirection==map.direction),
                i==0?Issue::LeftWheelConversion:Issue::RightWheelConversion);
        if (valid) {
            const float maxTorque=axis.wheelTorqueNmPerAmp*axis.maxAbsCurrentA;
            require(issues,cfg.controller.wheelTorqueLimitNm[i]<=
                maxTorque+1e-5f*std::max(cfg.controller.wheelTorqueLimitNm[i],maxTorque),
                Issue::WheelTorqueLimits);
        }
    }
    // 転倒保護の未採用・不正値を実機用途の起動条件で拒否する。
    require(issues,StateEstimator{cfg.estimator,cfg.domain}.attitudeLimitConfigured(),Issue::AttitudeLimit);
    const auto& gas=cfg.controller.gasCylinder;
    require(issues,!gas.installed || (gas.verified && gas.evaluate),Issue::GasCylinder);
    require(issues,std::isfinite(cfg.controller.positionReturnTimeS) &&
            cfg.controller.positionReturnTimeS>0,Issue::Lqr);
    return issues;
}

ArmReadinessIssue inspectArmMotorConfiguration(const MotorObservationConfig& cfg,bool can2Configured) noexcept
{
    auto issues=Issue::None;
    require(issues,cfg.rs06MappingVerified && MotorService::validRs06Ids(cfg.rs06.motorIds),Issue::Rs06Mapping);
    require(issues,C620Motor::validConfig(cfg.wheelContinuity[0]),Issue::LeftWheelContinuity);
    require(issues,C620Motor::validConfig(cfg.wheelContinuity[1]),Issue::RightWheelContinuity);
    require(issues,can2Configured,Issue::Can2NotConfigured);
    return issues;
}

ArmReadinessIssue inspectArmObservations(const ApplicationObservation& obs) noexcept
{
    // 独立機構判定の当該周期結果だけを報告。数学fixtureは実機認定としない。
    auto issues=Issue::None;
    if (!obs.cycle || !obs.motors || !obs.timing.sample_valid) {
        issues=missingObservation;
    } else {
        require(issues,obs.imu.valid && obs.imu.fresh,Issue::ImuUnavailable);
        const auto& m=*obs.motors;
        const bool rs=std::all_of(m.motors.rs06.begin(),m.motors.rs06.end(),
            [](const auto& a){return a.fresh && a.latest.has_value();});
        const bool wheel=std::all_of(m.motors.c620.begin(),m.motors.c620.end(),
            [](const auto& a){return a.fresh && a.latest && a.position &&
                a.continuity==C620ContinuityStatus::Continuous;});
        require(issues,rs && wheel && m.rs06MappingVerified && !m.can1BusOff && !m.can2BusOff,
                Issue::MotorsUnavailable);
        require(issues,obs.power.ready,Issue::PowerUnavailable);
        require(issues,obs.cycle->estimate.has_value(),Issue::EstimateUnavailable);
        require(issues,obs.cycle->estimate && !obs.cycle->estimate->fixtureOnly &&
            obs.cycle->mechanism==MechanismSafety::Safe,Issue::MechanismUnverified);
        require(issues,obs.cycle->sequence.state==RobotState::Disarmed,Issue::NotDisarmed);
    }
    require(issues,!obs.fault && (!obs.cycle || obs.cycle->observedFaults==FaultFlags::None),Issue::FaultActive);
    return issues;
}

// 起動時固定の非駆動プロファイル。CAD・校正・ゲイン・上限・ARM期限の
// 未検証値を人工fixtureで埋めない。所有者の寿命はControlCycleより長い。
struct ObservationCycle {
    PowerBoardService power{};
    RemoteControlService remote;
    DualSenseService usb;
    UsbHostPort usbHost{};
    std::uint8_t usbReportLength{};
    // 実機FIFO容量・配信仕様は未確定。ゼロ容量で最新状態と欠落数だけ記録。
    DiagnosticsService diagnostics;
    Can2ServiceLink can2;
    StatusIndicator indicator{};
    StatusIndicatorPort indicatorOutput{};
    StateEstimator estimator{StateEstimatorConfig{}};
    RobotSequence sequence{ArmTimeoutConfig{}};
    BalanceControl controller{BalanceControlConfig{}};
    MotorCommand converter{MotorCommandConfig{}};
    std::optional<ControlCycle> cycle{std::in_place, estimator, sequence, controller, converter};

    explicit ObservationCycle(const Can2ObservationProfile& profile={},
                              const DriveControlConfig& config={}) noexcept
        : remote{profile.operatorConfig},usb{remote,profile.usb},
          usbReportLength{profile.usb.hid.length},
          diagnostics{profile.faultSlots,profile.faultCapacity,nullptr,0,
                      profile.communication.tokenOrigin},
          can2{power,remote,diagnostics,profile.communication},
          indicator{profile.indicator},indicatorOutput{profile.indicator.verified?profile.indicatorOutput:IndicatorOutputConfig{}},
          estimator{config.estimator,config.domain},sequence{config.arm},controller{config.controller,config.domain},
          converter{config.converter,config.domain}
    {}

    void breakTiming() noexcept
    {
        // 観測不能区間をまたぐdtは使わない。状態機械と車輪原点は維持する。
        // このプロファイルはARM不可能。将来の稼働中停止判断には使わない。
        if (sequence.state() == RobotState::Disarmed || sequence.state() == RobotState::Fault) {
            cycle.emplace(estimator, sequence, controller, converter);
        }
    }
};

class Application final {
public:
    /*
     * 静的オブジェクトの初期値だけを確定する。通信初期化やモータ有効化は
     * 本番配線・校正条件が決まるまで追加しない。
     */
#ifdef BALANCING_F446_USB_BENCH
    BenchResetHold benchReset_{};
#endif
    bool init(const Can2ObservationProfile& profile={},bool requireCan2=false) noexcept
    {
        // 起動済みHostを別のApplicationへ暗黙再結合しない。
        if (watchdog_.summary().configured || (control_ && control_->usbHost.summary().started)) return false;
        // 明示CAN2設定の拒否は既存状態・参照先の寿命を変えない。
        if (requireCan2 && !Can2ServiceLink::validConfig(profile.communication)) return false;
        if (control_) control_->indicatorOutput.disable();
        observation_ = {};
        previousUs_.reset();
        health_={};
        cycleStarted_=false;
        allowWheelReferenceReset_=profile.allowWheelReferenceReset;
        ticket_.reset();
        watchdog_=WatchdogPort{profile.watchdog};
        observation_.watchdog=watchdog_.summary();
        const auto driveConfig=drive_runtime::configuration();
        control_.emplace(profile,driveConfig);
        driveIssues_=inspectArmConfiguration(driveConfig);
        observation_.armReadiness={driveIssues_|motorIssues_,missingObservation};
        initialized_ = true;
        return true;
    }

    void recordMotorConfiguration(const MotorObservationConfig& cfg,bool can2Configured) noexcept
    {
        // CANが成功した起動の固定値だけを保存。拒否した設定で診断を上書きしない。
        motorIssues_=inspectArmMotorConfiguration(cfg,can2Configured);
        observation_.armReadiness.configuration=driveIssues_|motorIssues_;
    }

    bool imuRecoveryAllowed() const noexcept
    {
        return initialized_ && control_ &&
            (control_->sequence.state()==RobotState::Disarmed ||
             control_->sequence.state()==RobotState::Fault);
    }

    bool resetWheelReference() noexcept
    {
        // 診断値から運転許可を作らない。状態機械の現在状態と未消費操作を
        // 直接確認し、FAULT解除・ARM・DISARMと原点更新を混同しない。
        if (!initialized_ || !control_ || !allowWheelReferenceReset_ || ticket_ ||
            health_.summary().inProgress || control_->sequence.state()!=RobotState::Disarmed ||
            control_->sequence.currentFault() || !control_->can2.referenceResetIdle() ||
            !control_->usb.referenceResetIdle()) return false;
        const auto now=observationClockUs();
        if (!now || (previousUs_ && *now<=*previousUs_) ||
            control_->power.snapshot(*now).faultObserved) return false;
        const auto generation=control_->estimator.resettableWheelGeneration();
        if (!generation) return false;
        const auto boundary=resetMotorWheelReference(*generation);
        if (!boundary) return false;
        // 受信側が両輪の同一世代を更新した場合だけ進める。
        // 主ループ内なので次回CAN配送/推定はこの同期完了後に行われる。
        control_->estimator.reset();
        observation_.motors.reset();
        observation_.cycle.reset();
        observation_.operatorTarget.reset();
        drive_runtime::beginCycle();
        control_->can2.publishTelemetry({},*boundary);
        observation_.armReadiness.observation=inspectArmObservations(observation_);
        return true;
    }

    bool bindWatchdog(WatchdogConfig config) noexcept
    {
        // 更新証跡の履歴を再初期化で消さない。最初の周期開始より前だけ結合。
        if (!initialized_ || watchdog_.summary().configured || cycleStarted_ ||
            !config.verified || !config.refresh) return false;
        watchdog_=WatchdogPort{config};
        observation_.watchdog=watchdog_.summary();
        return true;
    }

    void bindRuntime(MotorService& motors,MotorCanLink& link,CanTxScheduler& tx1,
                     CanTxScheduler& tx2,StopOutputConfig stop) noexcept
    {
        if (!control_) return;
        drive_runtime::bind(*control_->cycle,control_->sequence,motors,link,tx1,tx2,stop);
        driveIssues_=inspectArmConfiguration(drive_runtime::configuration(),drive_runtime::physicalDriveBound());
        observation_.armReadiness.configuration=driveIssues_|motorIssues_;
    }
    DualSenseService* usbLink() noexcept
    { return control_ && control_->usb.enabled()? &control_->usb:nullptr; }
    bool startUsbHost(UsbHostConfig config,UsbHostBackend backend) noexcept
    {
        if (!usbLink() || !observationClockUs() || config.reportLength!=control_->usbReportLength)
            return false;
        const bool started=control_->usbHost.start(config,backend);
        observation_.usbHost=control_->usbHost.summary();
        return started;
    }
    bool selectUsb(OperatorSource target,std::uint64_t now) noexcept
    { return usbLink() && usbLink()->selectSource(target,control_->sequence.state(),now); }
    Can2ServiceLink* can2Link() noexcept
    {
        return control_ && control_->can2.enabled() ? &control_->can2 : nullptr;
    }

    /*
     * 既存mainが両CANイベントを回収した直後の非駆動周期。
     * 実測時刻を採用し、TIM7の呼出し回数から2msを仮定しない。
     */
    void beginScheduledTick(std::uint32_t eventSequence) noexcept
    {
        if (!initialized_) return;
        cycleStarted_=true;
        ticket_.reset();
        if (const auto now=observationClockUs()) {
            const CycleTicket ticket{eventSequence,*now};
            if (health_.begin(ticket)) ticket_=ticket;
        } else {
            health_.abandon();
        }
        observation_.cycleHealth=health_.summary();
    }

    void runTick() noexcept
    {
        if (!initialized_) return;
        cycleStarted_=true;
        const bool processed=controlTick();
        if (ticket_) {
            // CAN回収から診断・表示まで戻った後にだけ証跡を確定する。
            if (const auto now=observationClockUs()) {
                if (const auto completion=health_.complete(*ticket_,*now,processed))
                    (void)watchdog_.refresh(*completion);
            } else {
                health_.abandon();
            }
            ticket_.reset();
        } else {
            health_.abandon();
        }
        observation_.cycleHealth=health_.summary();
        observation_.watchdog=watchdog_.summary();
        observation_.armReadiness.observation=inspectArmObservations(observation_);
    }

    bool controlTick() noexcept
    {
        if (!initialized_) {
            return false;
        }

        auto& timing_ = observation_.timing;
        ++timing_.control_ticks;
        observation_.motors.reset();
        observation_.imu = {};
        observation_.power = {};
        observation_.operatorTarget.reset();
        observation_.indicator.reset();
        observation_.cycle.reset();
        drive_runtime::beginCycle();
        timing_.sample_valid = false;
        timing_.elapsed_valid = false;
        timing_.sampled_at_us = 0;
        timing_.elapsed_us = 0;

        const auto* motors = motorObservation();
        if (!motors) {
            // 採取不能時に直前の鳴動を残さない。表示異常は駆動判定から独立。
            control_->indicatorOutput.disable();
            observation_.indicatorOutput=control_->indicatorOutput.summary();
            if (can2Link() && previousUs_) control_->can2.publishTelemetry({},*previousUs_);
            // 取得不能区間をまたいだ差分は一周期の実測値として公開しない。
            previousUs_.reset();
            if (!drive_runtime::handlesInvalidTiming()) control_->breakTiming();
            return false;
        }
        const auto nowUs = motors->motors.sampledAtUs;
        const bool monotonicSample=!previousUs_ || nowUs>*previousUs_;
        if (previousUs_) {
            if (nowUs == *previousUs_) {
                control_->can2.publishTelemetry({},nowUs);
                ++timing_.duplicate_samples;
                if (!drive_runtime::handlesInvalidTiming()) return false;
            }
            if (nowUs < *previousUs_) {
                // 逆行した時計で正常な基準を巻き戻さない。
                control_->can2.publishTelemetry({},*previousUs_);
                ++timing_.clock_regressions;
                // 逆行を論理表示へも伝え、復帰時に古い点滅/鳴動を再開しない。
                observation_.indicator=control_->indicator.update(control_->sequence.state(),
                    control_->sequence.currentFault(),nowUs);
                control_->indicatorOutput.disable();
                observation_.indicatorOutput=control_->indicatorOutput.summary();
                if (!drive_runtime::handlesInvalidTiming()) return false;
            }
            if (nowUs>*previousUs_) {
                timing_.elapsed_us = nowUs - *previousUs_;
                timing_.elapsed_valid = true;
            }
        }
        // 初回は採取時刻だけ有効。次の異なる時刻が来て初めて差分を得る。
        if (!previousUs_ || nowUs>*previousUs_) previousUs_ = nowUs;
        timing_.sampled_at_us = nowUs;
        timing_.sample_valid = true;
        // 同じCAN回収時刻でIMUを評価し、その周期のコピーを固定する。
        // 受信時刻やIMUの新規性はそれぞれの入力元が所有する。
        observation_.motors = *motors;
        observation_.imu = imuAttitude(nowUs);
        tickInput_ = {};
        auto& input = tickInput_;
        input.observations = {observation_.imu, motors->motors};
        observation_.power = control_->power.snapshot(nowUs);
        input.interlocks.powerReady = observation_.power.ready;
        // Piの明示解除は、同じ周期の新規観測が成立した場合のみ候補にする。
        // 実際の解除許可はDriveExecutionの停止送達と現在の実故障判定を
        // 通過してからRobotSequenceへ渡す。推定・校正は次のARM条件。
        const bool recoveryObservation=monotonicSample && timing_.elapsed_valid &&
            timing_.elapsed_us<6000u && observation_.power.ready &&
            !motors->can1BusOff && !motors->can2BusOff &&
            motors->observedFaults==FaultFlags::None;
        const auto can2Input=control_->can2.takeCycleInput(nowUs,control_->sequence.state(),
                                                          recoveryObservation);
        input.operations=can2Input.operations;
        // CAN側の選択要求を確定した後でUSBイベントを回収する。
        // 停止と非常停止はどちらのARMより優先し、状態判断を二重化しない。
        const auto usb=control_->usb.takeEvents(nowUs);
        input.operations.disarm |= usb.disarm;
        // 同周期の停止をFAULT解除に読み替えない。
        if (input.operations.disarm) input.operations.clearFaultAuthorized=false;
        input.operations.arm = (input.operations.arm || usb.arm) &&
            !input.operations.disarm && can2Input.faults==FaultFlags::None;
        input.observedFaults = motors->observedFaults | control_->power.takeObservedFaults(nowUs)
                               | can2Input.faults;
        // 既定はinterlocks=false。実機用固定構成の結合が成立した場合だけ
        // DriveRuntimeExecutionが現在観測・固定設定を照合して補う。
        // 初回・取得不能直後はfirstElapsed=0で推定を拒否する。
        observation_.cycle.emplace();
        drive_runtime::step(*control_->cycle,control_->sequence,
            control_->remote,observation_,input,*observation_.cycle);
        control_->can2.completeCycle(observation_.cycle->sequence,nowUs);
        observation_.fault = control_->sequence.currentFault();
        control_->diagnostics.updateStatus({nowUs,control_->sequence.state(),observation_.fault});
        observation_.diagnostics = control_->diagnostics.summary();
        observation_.can2 = control_->can2.summary();
        publishCan2Telemetry(nowUs);
        observation_.indicator = control_->indicator.update(control_->sequence.state(), observation_.fault, nowUs);
        (void)control_->indicatorOutput.apply(*observation_.indicator);
        observation_.indicatorOutput=control_->indicatorOutput.summary();
        // 最新コピーを周期で消費してからのみ、受信側の異常を解除する。
        // 受信側のfault消費は実機FAULT解除ではない。
        const bool consumed=acknowledgeMotorObservation(motors->generation);
        // FAULTの停止処理も一周期の完了。重複/逆行/未消費では更新しない。
        return consumed && monotonicSample && (!ticket_ || nowUs>=ticket_->startedAtUs);
    }

    /*
     * メインループの非ブロッキング診断処理を置く場所。
     * I2C/USB/CAN受信を統合する場合は制御周期の締切を妨げない設計が必要。
     */
    void poll() noexcept
    {
        if (!initialized_) {
            return;
        }
        // 受信・状態機械の更新後に背景送信を1件だけ試行する。
        // USB Hostは余剰時間に一段だけ処理。制御周期側には列挙待ちを置かない。
        if (control_->usbHost.summary().started) {
            if (const auto now=observationClockUs()) {
                control_->usbHost.poll(*now);
                if (const auto event=control_->usbHost.takeConnectionEvent()) {
                    if (event->connected) (void)control_->usb.connect(event->generation,event->atUs);
                    else (void)control_->usb.disconnect(event->generation,event->atUs);
                }
                if (const auto report=control_->usbHost.takeReport()) {
                    (void)control_->usb.receive(report->token.generation,report->sequence,
                        report->data.data(),report->length,report->receivedAtUs,*now);
#if defined(BALANCING_F446_USB_BENCH) && (defined(__arm__) || defined(__thumb__))
                    // 机上試験専用。駆動未結合のビルドでFAULTから戻すため再起動する。
                    // CREATE（byte 9の0x10）は公開情報に基づく割当。
                    if (report->length==64 && report->data[0]==0x01 &&
                        benchReset_.update(control_->sequence.state()==RobotState::Fault,
                                           (report->data[9]&0x10)!=0,report->receivedAtUs))
                        NVIC_SystemReset();
#endif
                }
                observation_.usbHost=control_->usbHost.summary();
            }
        }
        drive_runtime::poll();
        if (can2Link()) serviceCan2ApplicationTx();
    }

    /* 試験・診断でC ABIから観測するだけのカウンタ。
     * 実行時刻の正確性や安全動作の証明にはならない。 */
    std::uint32_t controlTickCount() const noexcept
    {
        return observation_.timing.control_ticks;
    }

    bool timingSnapshot(BF446AppTimingSnapshot* snapshot) const noexcept
    {
        if (!initialized_ || snapshot == nullptr) {
            return false;
        }
        *snapshot = observation_.timing;
        return true;
    }

    std::optional<ApplicationObservation> observation() const noexcept
    {
        return initialized_ ? std::optional<ApplicationObservation>{observation_} : std::nullopt;
    }

private:
    void publishCan2Telemetry(std::uint64_t nowUs) noexcept
    {
        if (!can2Link()) return;
        using namespace protocol;
        Can2Telemetry frames{};
        // 状態・故障は既存Sequenceから得る。未割当ビットは0のままとし、
        // 有効性の意味をここで新規定義しない。物理量は独立した正常観測だけ配信。
        // PROTO-REMOTE-001の標準操作元はUSB。未校正時は選択元を
        // 初期化できないが、状態監視まで停止させない。ワイヤ上では
        // 既定方針を報告するだけで、入力有効化・ARM権限には使用しない。
        const auto source=control_->remote.selectedSource().value_or(OperatorSource::UsbDualSense);
        const auto state=static_cast<WireRobotState>(control_->sequence.state());
        const auto bits=observation_.fault
            ? static_cast<std::uint16_t>(observation_.fault->triggerFlags |
                                         observation_.fault->subsequentFlags) : std::uint16_t{0};
        frames.robot=RobotStatusPayload{state,static_cast<WireInputSource>(source),0,bits,0};
        const auto& imu=observation_.imu;
        if (imu.valid && imu.fresh) {
            frames.attitude=AttitudeAngle{imu.pitchRad,imu.rollRad};
            frames.attitudeRate=AttitudeRate{imu.pitchRateRadS,imu.rollRateRadS};
            frames.yawRate=YawRate{imu.yawRateRadS};
        }
        const auto& estimated=observation_.cycle->estimate;
        if (estimated && !estimated->fixtureOnly) {
            frames.chassis=protocol::ChassisState{estimated->chassis.positionM,
                                                 estimated->chassis.velocityMps};
            frames.leftLeg=LeftLegState{estimated->legs[0].mechanism.lengthM,
                                       estimated->legs[0].mechanism.thetaBodyRad};
            frames.rightLeg=RightLegState{estimated->legs[1].mechanism.lengthM,
                                         estimated->legs[1].mechanism.thetaBodyRad};
        }
        if (observation_.operatorTarget) {
            const auto& target=*observation_.operatorTarget;
            frames.target=ControlTarget{target.speed_m_s,target.yaw_rate_rad_s};
        }
        // 車輪角速度換算、周期超過累計の取得は未接続。0で代用しない。
        control_->can2.publishTelemetry(frames,nowUs);
    }

    Issue driveIssues_{Issue::DrivePathUnavailable};
    Issue motorIssues_{missingCan};
    CycleHealthMonitor health_{};
    WatchdogPort watchdog_{};
    std::optional<CycleTicket> ticket_{};
    ApplicationObservation observation_{};
    ControlTickInput tickInput_{};
    std::optional<ObservationCycle> control_{};
    std::optional<std::uint64_t> previousUs_{};
    bool initialized_{false};
    bool cycleStarted_{false};
    bool allowWheelReferenceReset_{false};
};

// 静的に一つだけ保持。malloc/newも静的初期化時のHAL利用も行わない。
Application application;


bool initializeApplicationRuntime(const Can2ObservationProfile& profile) noexcept
{
    // 一回限りの明示設定。既存の非駆動CAN2初期化とは別に成功時だけ公開する。
    if (application.observation() || profile.communication.allowMockPowerRequests ||
        (profile.faultCapacity && !profile.faultSlots)) return false;
    return application.init(profile,true);
}

void bindApplicationRuntime(MotorService& motors,MotorCanLink& link,CanTxScheduler& tx1,
                            CanTxScheduler& tx2,StopOutputConfig stop) noexcept
{
    application.bindRuntime(motors,link,tx1,tx2,stop);
}

bool initializeCan2Observation(const Can2ObservationProfile& profile) noexcept
{
    // C ABIの既定起動からは利用しない。模擬電源送信を実ランタイムへ持ち込まない。
    if (profile.communication.allowMockPowerRequests ||
        (profile.faultCapacity && !profile.faultSlots) || application.can2Link()) return false;
    // 既存Applicationの初期化拒否・不正設定を成功扱いしない。
    return application.init(profile,true);
}

void recordApplicationMotorConfiguration(const MotorObservationConfig& cfg,bool can2Configured) noexcept
{ application.recordMotorConfiguration(cfg,can2Configured); }

bool resetApplicationWheelReference() noexcept { return application.resetWheelReference(); }

bool bindApplicationWatchdog(WatchdogConfig config) noexcept { return application.bindWatchdog(config); }

DualSenseService* applicationDualSense() noexcept { return application.usbLink(); }
bool startApplicationUsbHost(UsbHostConfig config,UsbHostBackend backend) noexcept
{ return application.startUsbHost(config,backend); }
bool selectApplicationUsbSource(OperatorSource target,std::uint64_t now) noexcept
{ return application.selectUsb(target,now); }

Can2ServiceLink* applicationCan2Link() noexcept
{
    return application.can2Link();
}

std::optional<ApplicationObservation> applicationObservation() noexcept
{
    return application.observation();
}

} // namespace balancing

// main.cはCとしてコンパイルするので、公開関数だけCリンケージにする。
extern "C" {

/* CubeMX CからC++を初期化するブリッジ。リンク境界以外の処理を持たない。 */
bool balancing_app_imu_recovery_allowed(void)
{
    return balancing::application.imuRecoveryAllowed();
}

bool balancing_app_init(void)
{
    // 明示設定済みなら既存構成を保持。既定初期化の拒否はmainへ返す。
    if (balancing::applicationCan2Link()) return true;
    const auto& config=balancing::productionRuntimeConfig;
    if (!balancing::validRuntimeConnections(config)) return false;
#if defined(BALANCING_F446_USB_BENCH) && (defined(__arm__) || defined(__thumb__))
    // 試験用のみRGBを結合する。3色はLowで点灯、Highで消灯（実基板で利用者が確認）。ブザーは未結合。
    auto profile=config.application;
    profile.indicatorOutput=balancing::makeF446IndicatorOutput({false,false,false,true},true);
    profile.indicatorOutput.pins[3]={};
    return balancing::application.init(profile,config.selfDefinedCan2);
#else
    return balancing::application.init(config.application,config.selfDefinedCan2);
#endif
}

/* タイマ番号をCAN回収前に記録。主ループからだけ呼ぶ。 */
void balancing_app_begin_control_tick(uint32_t event_sequence)
{
    balancing::application.beginScheduledTick(event_sequence);
}

/* メインのタイマ側から呼ぶC ABI。制御ロジックはC++内に閉じる。 */
void balancing_app_control_tick(void)
{
    balancing::application.runTick();
}

/* 低優先度のポーリング入口。ISR内のブロッキング動作を増やさない。 */
void balancing_app_poll(void)
{
    balancing::application.poll();
}

/* ホスト試験でブリッジの呼出し整合を検証するための読み取り専用API。 */
uint32_t balancing_app_control_tick_count(void)
{
    return balancing::application.controlTickCount();
}

/* 主ループの診断コピー。センサ・駆動の状態判定とは分離する。 */
bool balancing_app_timing_snapshot(BF446AppTimingSnapshot* snapshot)
{
    return balancing::application.timingSnapshot(snapshot);
}

} // extern "C"
