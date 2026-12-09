#include "balancing_f446_imu_bridge.h"
#include "balancing_app_bridge.h"
#include "balancing/device/ImuObservation.hpp"
#include "balancing/device/MotorObservation.hpp"

namespace {
struct ImuRuntime {
    balancing::I2cPort port;
    balancing::Bno055 sensor;
    balancing::ImuAttitudeSource attitude;
    const balancing::ImuCalibrationConfig calibration;
    std::optional<std::uint64_t> calibrationSince{};
    bool autoCalibrationCancelled{false};
    ImuRuntime(I2C_HandleTypeDef& h,const balancing::ImuRuntimeConfig& config) noexcept
        : port{h,config.port},sensor{port,config.sensor},attitude{config.filter},
          calibration{config.calibration} {}

    void cancelCalibration() noexcept
    {
        if (!calibrationSince) return;
        calibrationSince.reset();
        // 途中の平均値を次回の校正へ持ち越さない。
        attitude.reset(true);
    }

    bool calibrationAllowed(std::uint64_t now,bool stopped) const noexcept
    {
        if (!calibrationSince || !stopped || now<*calibrationSince ||
            now-*calibrationSince>=calibration.sessionTimeoutUs) return false;
        return !calibration.stationaryThroughout ||
            calibration.stationaryThroughout(calibration.context,*calibrationSince,now);
    }
};
std::optional<ImuRuntime> runtime;
}
bool balancing::startImuObservation(I2C_HandleTypeDef* handle,const ImuRuntimeConfig& config) noexcept
{
    if (runtime || handle==nullptr || handle->Instance!=I2C1 || !observationClockUs()) return false;
    // 既定未検証ならI2Cレジスタに触れない。物理運用の期限を推測しない。
    if (!config.port.verified || !config.port.timeoutUs || !config.sensor.maxRequestWaitUs) return false;
    // 明示校正設定の不整合は周辺開始前に拒否する。stationaryThroughout未指定時はDISARMED+IMU静止窓を使用。
    const auto& cal=config.calibration;
    if (cal.verified && (!cal.sessionTimeoutUs ||
        !config.sensor.timingVerified || !config.sensor.maxEvidenceWindowUs ||
        !balancing::ImuAttitudeSource{config.filter}.configured())) return false;
    runtime.emplace(*handle,config);
    // IRQは同一I2CハンドルのHALイベントのみ。優先度は既存CAN/TIMより低くする。
    HAL_NVIC_SetPriority(I2C1_EV_IRQn, 6, 0);
    HAL_NVIC_SetPriority(I2C1_ER_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
    return true;
}
extern "C" bool balancing_f446_imu_start(I2C_HandleTypeDef* handle)
{
    const auto& config=balancing::productionRuntimeConfig.imu;
    if (!config.port.verified) return true;
    return balancing::startImuObservation(handle,config);
}
bool balancing::requestImuCalibration() noexcept
{
    if (!runtime || runtime->calibrationSince || !runtime->calibration.verified ||
        !runtime->attitude.configured() ||
        runtime->sensor.state()!=Bno055State::Observing ||
        !balancing_app_imu_recovery_allowed()) return false;
    const auto now=observationClockUs();
    if (!now || (runtime->calibration.stationaryThroughout &&
        !runtime->calibration.stationaryThroughout(runtime->calibration.context,*now,*now)))
        return false;
    // 受理時に旧バイアスと姿勢を破棄。古い観測の時刻上限は維持する。
    runtime->autoCalibrationCancelled=false;
    runtime->attitude.reset(true);
    runtime->calibrationSince=*now;
    return true;
}

void balancing::cancelImuCalibration() noexcept
{
    if (runtime) {
        runtime->autoCalibrationCancelled=true;
        runtime->cancelCalibration();
    }
}

extern "C" bool balancing_f446_request_imu_calibration(void)
{
    return balancing::requestImuCalibration();
}

extern "C" void balancing_f446_cancel_imu_calibration(void)
{
    balancing::cancelImuCalibration();
}

extern "C" void balancing_f446_imu_poll(void)
{
    if (!runtime) return;
    const auto now=balancing::observationClockUs();
    if (!now) {
        runtime->cancelCalibration();
        runtime->attitude.invalidate();
        return;
    }
    const bool stopped=balancing_app_imu_recovery_allowed();
    // サンプルがなくても静止証明・非駆動条件・期限を継続確認する。
    if (runtime->calibrationSince && !runtime->calibrationAllowed(*now,stopped))
        runtime->cancelCalibration();
    if (runtime->sensor.state()==balancing::Bno055State::Failed) {
        runtime->cancelCalibration();
        runtime->attitude.invalidate();
    }
    runtime->sensor.poll(*now,stopped);
    if (runtime->sensor.state()==balancing::Bno055State::Failed) {
        runtime->cancelCalibration();
        runtime->attitude.invalidate();
    } else if (stopped && runtime->attitude.recoveryRequired()) runtime->attitude.reset();
    if (runtime->calibration.verified && !runtime->calibration.stationaryThroughout &&
        !runtime->autoCalibrationCancelled && !runtime->calibrationSince &&
        !runtime->attitude.biasReady() && !runtime->attitude.recoveryRequired() &&
        runtime->sensor.state()==balancing::Bno055State::Observing && stopped) {
        (void)balancing::requestImuCalibration();
    }
    if (const auto sample=runtime->sensor.takeSample()) {
        // 校正開始より前に取得した証拠窓は、新しいセッションに流用しない。
        const bool stationary=runtime->calibrationSince &&
            sample->earliestUs>=*runtime->calibrationSince;
        runtime->attitude.accept(*sample,stationary,*now);
        // 校正が揃っても、次の新規測定で姿勢が成立するまでは無効。
        if (runtime->calibrationSince && runtime->attitude.biasReady())
            runtime->calibrationSince.reset();
    }
}
balancing::ImuAttitude balancing::imuAttitude(std::uint64_t nowUs) noexcept
{
    return runtime ? runtime->attitude.attitude(nowUs) : ImuAttitude{};
}
extern "C" void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef* h)
{ if (runtime) runtime->port.onCompletion(h,false,false); }
extern "C" void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef* h)
{ if (runtime) runtime->port.onCompletion(h,true,false); }
extern "C" void HAL_I2C_ErrorCallback(I2C_HandleTypeDef* h)
{ if (runtime) runtime->port.onCompletion(h,false,true); }
