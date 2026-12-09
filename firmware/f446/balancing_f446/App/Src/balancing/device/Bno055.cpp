#include "balancing/device/Bno055.hpp"
#include "balancing/device/I2cPort.hpp"

namespace balancing {
namespace {
// Bosch BST-BNO055-DS000-18 pp.36,40-41,56,92。非融合モードのACC/GYRは別更新。
constexpr std::uint8_t drdy = 0x11u;
constexpr std::uint64_t powerOnWaitUs = 650000u;
constexpr std::uint64_t legacyPollUs = 10000u; // 旧版(0x0311等)の100Hz時間駆動間隔
constexpr std::uint64_t statusPollUs = 1000u; // DRDYポーリング間隔(I2Cバス占有を抑制)
constexpr std::uint64_t configWaitUs = 19000u;
constexpr std::uint64_t runWaitUs = 7000u;
float signedWord(const std::array<std::uint8_t,18>& bytes, std::size_t i) noexcept
{
    const int raw = static_cast<int>(bytes[i]) | (static_cast<int>(bytes[i+1]) << 8);
    return static_cast<float>(raw >= 32768 ? raw - 65536 : raw);
}
}
Bno055::Bno055(I2cPort& port, Bno055Config config) noexcept
    : port_{port}, config_{config},
      state_{port.state() == I2cState::Idle && config.maxRequestWaitUs
             ? Bno055State::Initializing : Bno055State::Unverified}
{}
void Bno055::poll(std::uint64_t nowUs,bool allowRecovery) noexcept
{
    if (state_ == Bno055State::Unverified) return;
    if (lastPoll_ && nowUs < *lastPoll_) {
        state_ = Bno055State::Failed; sample_.reset(); return;
    }
    if (!lastPoll_) waitSince_=nowUs;
    lastPoll_ = nowUs;
    if (state_==Bno055State::Failed) {
        // 非駆動に移るまで旧測定は無効。失敗連発でもリトライ頻度を制限。
        if (!allowRecovery) return;
        if (!retrySince_) { retrySince_=nowUs; return; }
        if (nowUs-*retrySince_<powerOnWaitUs) return;
        retrySince_=nowUs;
        if (!port_.recover()) return;
        state_=Bno055State::Initializing;
        step_=Step::Page0;
        requestSince_.reset();
        retrySince_.reset();
        sample_.reset(); ready_=0; lowerBound_=0; drdySupported_=false; statusWait_=false;
        return;
    }
    if (step_==Step::PowerOnWait || step_==Step::LegacyWait) {
        const bool boot=step_==Step::PowerOnWait;
        if (nowUs-waitSince_ >= (boot?powerOnWaitUs:legacyPollUs)) {
            step_=boot?Step::Page0:Step::Data;
            lowerBound_=nowUs;
        }
        return;
    }
    const auto bus = port_.poll(nowUs);
    if (bus == I2cState::Error || bus == I2cState::TimedOut || bus == I2cState::Unverified) {
        state_ = Bno055State::Failed; sample_.reset(); return;
    }
    if (bus == I2cState::Pending) return;
    if (bus == I2cState::Complete) {
        if (const auto result = port_.takeCompletion()) complete(*result);
        requestSince_.reset();
        return; // 1回のpollで転送完了と次要求を連続処理しない
    }
    if (step_ == Step::WaitConfig || step_ == Step::WaitRun) {
        const auto wait = step_ == Step::WaitConfig ? configWaitUs : runWaitUs;
        if (nowUs - waitSince_ >= wait) {
            step_ = step_ == Step::WaitConfig ? Step::Units : Step::CheckMode;
        }
        return;
    }
    if (step_ == Step::Status && statusWait_) {
        if (nowUs - waitSince_ < statusPollUs) return;
        statusWait_ = false;
    }
    if (!requestSince_) requestSince_ = nowUs;
    if (nowUs - *requestSince_ >= config_.maxRequestWaitUs) {
        state_ = Bno055State::Failed; sample_.reset(); return;
    }
    I2cState result = I2cState::Error;
    switch (step_) {
    case Step::Page0: case Step::Page0Again: result = port_.requestWrite(0x07,0,nowUs); break;
    case Step::Identity: result = port_.requestRead(0x00,6,nowUs); break;
    case Step::ConfigMode: result = port_.requestWrite(0x3d,0,nowUs); break;
    case Step::Units: result = port_.requestWrite(0x3b,0x82,nowUs); break;
    case Step::MapWrite: result = port_.requestWrite(0x41,0x24,nowUs); break;
    case Step::SignWrite: result = port_.requestWrite(0x42,0,nowUs); break;
    case Step::Map: result = port_.requestRead(0x41,2,nowUs); break;
    case Step::MapCheck: result = port_.requestRead(0x3b,1,nowUs); break;
    case Step::Page1: result = port_.requestWrite(0x07,1,nowUs); break;
    case Step::Enable: result = port_.requestWrite(0x10,drdy,nowUs); break;
    case Step::EnableCheck: result = port_.requestRead(0x10,1,nowUs); break;
    case Step::Run: result = port_.requestWrite(0x3d,5,nowUs); break;
    case Step::CheckMode: result = port_.requestRead(0x3d,1,nowUs); break;
    case Step::Flush: case Step::Status: result = port_.requestRead(0x37,1,nowUs); break;
    case Step::Data: result = port_.requestRead(0x08,18,nowUs); break;
    default: break;
    }
    if (result != I2cState::Pending && result != I2cState::Busy) {
        state_ = Bno055State::Failed; sample_.reset();
    }
}
void Bno055::complete(const I2cCompletion& r) noexcept
{
    auto fail = [&] { state_ = Bno055State::Failed; sample_.reset(); };
    switch (step_) {
    case Step::Page0: step_=Step::Identity; break;
    case Step::Identity:
        // 旧版も診断読み出し可能。ただしDRDYがない版の新規性は証明しない。
        if (r.bytes[0]!=0xa0) { fail(); break; }
        drdySupported_=((unsigned(r.bytes[5])<<8)|r.bytes[4])>=0x0314u;
        step_=Step::ConfigMode; break;
    case Step::ConfigMode: waitSince_=r.completedAtUs; step_=Step::WaitConfig; break;
    case Step::Units: step_=Step::MapWrite; break;
    case Step::MapWrite: step_=Step::SignWrite; break;
    case Step::SignWrite: step_=Step::Map; break;
    case Step::Map:
        // センサ内部の軸変更を勝手に取り込まない。取付変換は姿勢フィルタが所有。
        if (r.bytes[0]!=0x24 || r.bytes[1]!=0) { fail(); break; }
        step_=Step::MapCheck; break;
    case Step::MapCheck:
        if ((r.bytes[0]&0x03u)!=0x02u) { fail(); break; }
        step_=drdySupported_?Step::Page1:Step::Run; break;
    case Step::Page1: step_=Step::Enable; break;
    case Step::Enable: step_=Step::EnableCheck; break;
    case Step::EnableCheck:
        if ((r.bytes[0]&drdy)!=drdy) { fail(); break; }
        step_=Step::Page0Again; break;
    case Step::Page0Again: step_=Step::Run; break;
    case Step::Run: waitSince_=r.completedAtUs; step_=Step::WaitRun; break;
    case Step::CheckMode:
        if ((r.bytes[0]&0x0fu)!=5) { fail(); break; }
        state_=Bno055State::Observing;
        step_=drdySupported_?Step::Flush:Step::LegacyWait;
        waitSince_=r.completedAtUs; break;
    case Step::Flush:
        // バースト読み出し中のDRDYが次の同一データを再認定しないように捨てる。
        // read-clear時刻は転送区間内にあるため要求時刻を保守的な下限とする。
        lowerBound_=r.startedAtUs; ready_=0; statusWait_=false; step_=Step::Status; break;
    case Step::Status:
        ready_ |= r.bytes[0]&drdy;
        if (ready_==drdy) {
            statusWait_=false;
            step_=Step::Data;
        } else if (config_.maxEvidenceWindowUs &&
                   r.completedAtUs-lowerBound_ >= config_.maxEvidenceWindowUs) {
            statusWait_=false;
            step_=Step::Flush;
        } else {
            waitSince_=r.completedAtUs;
            statusWait_=true;
        }
        break;
    case Step::Data: {
        TimedImuSample next{};
        for (std::size_t i=0;i<3;++i) {
            next.value.accel_m_s2[i]=signedWord(r.bytes,2*i)*0.01f;
            next.value.gyro_rad_s[i]=signedWord(r.bytes,12+2*i)*(1.0f/900.0f);
        }
        next.earliestUs=lowerBound_;
        next.completedAtUs=r.completedAtUs;
        // ACC/GYRの同時刻性は主張しない。窓の妥当性を実測確認した場合だけ利用可。
        // 0x0314未満(0x0311等)はLegacyWaitの100Hz(>=10ms)経過後の読み出しを新規測定として受理。
        const bool timedUpdate=drdySupported_ ||
            (r.startedAtUs>=waitSince_ && r.startedAtUs-waitSince_>=legacyPollUs);
        next.newMeasurementProven=timedUpdate && config_.timingVerified && config_.maxEvidenceWindowUs &&
            r.completedAtUs-lowerBound_ < config_.maxEvidenceWindowUs;
        sample_=next;
        statusWait_=false;
        step_=drdySupported_?Step::Flush:Step::LegacyWait;
        waitSince_=r.completedAtUs; break;
    }
    default: fail(); break;
    }
}
std::optional<TimedImuSample> Bno055::takeSample() noexcept
{
    auto result=sample_; sample_.reset(); return result;
}
}
