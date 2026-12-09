#include "balancing_f446_imu_bridge.h"
#include "balancing/device/ImuObservation.hpp"
#include "balancing/device/MotorObservation.hpp"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

using namespace balancing;
extern "C" void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef*);
extern "C" void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef*);
extern "C" void HAL_I2C_ErrorCallback(I2C_HandleTypeDef*);
namespace {
I2C_TypeDef registers{};
std::uint32_t primask{};
std::uint64_t clockUs{};
struct Transfer {
    I2C_HandleTypeDef* handle{};
    std::uint16_t reg{},size{};
    std::uint8_t* buffer{};
    bool write{};
} pending;
unsigned calls{}, irqs{};
bool failStart{}, stopped=true, stationary=false;
std::uint64_t stationarySince{};
unsigned aborts{}, reinits{}, resets{};
bool stuckBus{}, failInit{};
std::array<std::array<std::uint8_t,128>,2> regs{};
unsigned page{};
std::uint64_t enteredConfig{}, enteredRun{};
void setup()
{
    regs={};
    regs[0][0]=0xa0;
    regs[0][4]=0x14;
    regs[0][5]=3;
    regs[0][0x41]=0x24;
    page=0;
    pending={};
    calls=irqs=0;
    registers.SR2=0;
    failStart=false; stuckBus=false; failInit=false;
    aborts=reinits=resets=0;
    enteredConfig=enteredRun=0;
}
void word(unsigned reg,int v)
{
    const auto value=static_cast<std::uint16_t>(v);
    regs[0][reg]=static_cast<std::uint8_t>(value);
    regs[0][reg+1]=static_cast<std::uint8_t>(value>>8);
}
void complete(I2cPort* port,bool error=false)
{
    assert(pending.handle);
    const auto req=pending; pending={};
    if (!error) {
        if (req.write) {
            if (req.reg==7) page=req.buffer[0];
            else {
                regs[page][req.reg]=req.buffer[0];
                if (page==0 && req.reg==0x3d) {
                    if (req.buffer[0]==0) enteredConfig=clockUs;
                    else enteredRun=clockUs;
                }
                if (page==0 && req.reg==0x3b) assert(clockUs-enteredConfig>=19000);
            }
        } else {
            if (page==0 && req.reg==0x37) assert(clockUs-enteredRun>=7000);
            for (unsigned i=0;i<req.size;++i) req.buffer[i]=regs[page][req.reg+i];
            if (page==0 && req.reg==0x37) regs[0][0x37]=0;
        }
    }
    req.handle->State=HAL_I2C_STATE_READY;
    if (port) port->onCompletion(req.handle,req.write,error);
    else if (error) HAL_I2C_ErrorCallback(req.handle);
    else if (req.write) HAL_I2C_MemTxCpltCallback(req.handle);
    else HAL_I2C_MemRxCpltCallback(req.handle);
}
HAL_StatusTypeDef begin(I2C_HandleTypeDef* h,std::uint16_t address,std::uint16_t reg,
    std::uint16_t mem,std::uint8_t* bytes,std::uint16_t size,bool write)
{
    assert(address==0x50 && mem==1 && !pending.handle);
    ++calls;
    if (failStart) return HAL_ERROR;
    pending={h,reg,size,bytes,write};
    h->State=HAL_I2C_STATE_BUSY;
    return HAL_OK;
}
AttitudeFilterConfig filterConfig()
{
    AttitudeFilterConfig config{};
    config.mount={{0,1,2},{1,1,1},true};
    config.bias_samples_required=2;
    config.gravity_min_m_s2=9;
    config.gravity_max_m_s2=11;
    config.gyro_tau_s=0.018f;
    config.max_sample_dt_s=0.05f;
    config.verified=true;
    config.stationary_gyro_max_rad_s=2.0f;
    return config;
}
void near(float x,float y) { assert(std::fabs(x-y)<1e-5f); }
void testTransport()
{
    setup();
    I2C_HandleTypeDef h{I2C1,HAL_I2C_STATE_READY};
    I2cPort port{h,{5000,true}};
    registers.SR2=I2C_SR2_BUSY;
    assert(port.requestRead(0,1,0)==I2cState::Busy && calls==0);
    registers.SR2=0;
    assert(port.requestRead(0,1,0)==I2cState::Pending);
    assert(port.requestWrite(3,1,1)==I2cState::Pending && calls==1);
    I2C_HandleTypeDef other{I2C1,HAL_I2C_STATE_READY};
    port.onCompletion(&other,false,false);
    assert(port.poll(2)==I2cState::Pending);
    complete(&port);
    assert(port.poll(3)==I2cState::Complete);
    assert(port.requestRead(0,1,3)==I2cState::Complete);
    assert(port.takeCompletion()->bytes[0]==0xa0);
    assert(port.requestRead(0,1,4)==I2cState::Pending);
    assert(port.poll(5004)==I2cState::TimedOut);
    complete(&port); // 期限後の通知を次の転送完了に流用しない。
    assert(port.poll(5005)==I2cState::TimedOut && !port.takeCompletion());
    assert(port.requestRead(0,1,5006)==I2cState::TimedOut && calls==2);
    I2cPort nack{h,{5000,true}};
    assert(nack.requestRead(0,1,6000)==I2cState::Pending);
    complete(&nack,true);
    assert(nack.poll(6001)==I2cState::Error);
    assert(!nack.takeCompletion());
    assert(nack.recover() && reinits==1 && resets==1);
    assert(nack.requestRead(0,1,6002)==I2cState::Pending);
    assert(nack.poll(11002)==I2cState::TimedOut);
    assert(nack.recover() && aborts==1 && !pending.handle);
    // 遅れた旧callbackは次の要求の前に捨てる。
    nack.onCompletion(&h,false,false);
    assert(nack.requestRead(0,1,11003)==I2cState::Pending);
    assert(nack.poll(11004)==I2cState::Pending);
    complete(&nack);
    assert(nack.poll(11005)==I2cState::Complete && nack.takeCompletion());
    stuckBus=true;
    registers.SR2=I2C_SR2_BUSY;
    assert(!nack.recover() && nack.state()==I2cState::Error);
    stuckBus=false;
    failInit=true;
    assert(!nack.recover());
    failInit=false;
    assert(nack.recover());
    I2cPort disabled{h,{}};
    assert(disabled.requestRead(0,1,0)==I2cState::Unverified);
}
void testAttitudeSourceFreshness()
{
    ImuAttitudeSource source{filterConfig()};
    assert(!source.attitude(0).valid);
    TimedImuSample sample{{{0,0,9.81f},{0,0.125f,0}},1000,1001,true};
    auto unproven=sample;unproven.newMeasurementProven=false;
    assert(!source.accept(unproven,true,1001));
    assert(!source.accept(sample,true,999)); // 未来完了は受理しない
    assert(source.accept(sample,true,1001));
    assert(!source.accept(sample,true,1002));
    sample.earliestUs=2000;sample.completedAtUs=2001;
    assert(source.accept(sample,true,2001));
    assert(!source.attitude(2001).valid);
    assert(!source.accept(sample,false,2002)); // 校正完了と同時刻
    auto disturbed=sample;
    disturbed.earliestUs=2500;disturbed.completedAtUs=2501;
    disturbed.value.accel_m_s2[2]=20;
    assert(!source.accept(disturbed,false,2501));
    assert(!source.recoveryRequired());
    sample.earliestUs=3000;sample.completedAtUs=3001;
    sample.value.gyro_rad_s[1]=0.2f;
    assert(source.accept(sample,false,3001));
    const auto frozen=source.attitude(3001);
    assert(frozen.valid && frozen.fresh && frozen.receivedAtUs==3000);
    near(frozen.pitchRateRadS,0.075f);
    // 何度コピーしても元の測定時刻を進めない。現行期限は50ms未満。
    assert(source.attitude(52999).receivedAtUs==3000 && source.attitude(52999).fresh);
    assert(!source.attitude(53000).fresh);
    assert(!source.attitude(2999).valid);
    assert(!source.accept(sample,false,4000));
    sample.earliestUs=4000;sample.completedAtUs=4001;
    sample.value.gyro_rad_s[1]=-0.075f;
    assert(source.accept(sample,false,4001));
    near(source.attitude(4001).pitchRateRadS,-0.2f);
    near(frozen.pitchRateRadS,0.075f);
    assert(frozen.receivedAtUs==3000);
    sample.earliestUs=5000;sample.completedAtUs=5001;
    sample.value.gyro_rad_s[2]=std::numeric_limits<float>::quiet_NaN();
    assert(!source.accept(sample,false,5001));
    // 不良観測後は非駆動でresetするまで旧姿勢を利用しない。
    assert(!source.attitude(5001).valid);
    assert(source.attitude(5001).receivedAtUs==4000);
    sample.value.gyro_rad_s[2]=0;
    sample.earliestUs=6000;sample.completedAtUs=6001;
    assert(!source.accept(sample,false,6001));
    source.reset();
    assert(source.accept(sample,false,6001));
    sample.earliestUs=66000;sample.completedAtUs=66001;
    assert(!source.accept(sample,false,66001) && source.recoveryRequired());
    source.reset(true);
    sample.earliestUs=67000;sample.completedAtUs=67001;
    assert(source.accept(sample,true,67001));
    assert(!source.attitude(67001).valid);
    sample.earliestUs=68000;sample.completedAtUs=68001;
    assert(source.accept(sample,true,68001));
    sample.earliestUs=69000;sample.completedAtUs=69001;
    assert(source.accept(sample,false,69001));
}

void testBno()
{
    setup();
    I2C_HandleTypeDef h{I2C1,HAL_I2C_STATE_READY};
    I2cPort port{h,{5000,true}};
    // 20msの証拠窓は人工試験条件であり、実機値ではない。
    Bno055 sensor{port,{20000,5000,true}};
    clockUs=0;
    auto advance=[&]{
        clockUs+=100;
        sensor.poll(clockUs);
        if (pending.handle) complete(&port);
    };
    advance();
    clockUs+=649800;advance();
    assert(calls==0);
    clockUs+=100;advance();
    for(unsigned i=0;i<500 && sensor.state()!=Bno055State::Observing;++i) advance();
    assert(sensor.state()==Bno055State::Observing);
    assert(regs[1][0x10]==0x11 && regs[0][0x3d]==5);
    // Flushで既存DRDYを捨て、片側だけではバーストを開始しない。またStatusは1000us間隔で間引く。
    regs[0][0x37]=0x11;
    for(unsigned i=0;i<4;++i) advance();
    assert(!sensor.takeSample());
    const unsigned callsAfterFirstStatus=calls;
    regs[0][0x37]=1;
    for(unsigned i=0;i<8;++i) advance(); // 800us < 1000us: 追加のI2C読み出しを出さない
    assert(calls==callsAfterFirstStatus);
    for(unsigned i=0;i<4;++i) advance(); // >=1000us経過でStatusを1回再読出し
    assert(calls==callsAfterFirstStatus+1u);
    assert(!sensor.takeSample());
    word(0x08,-100);word(0x0a,0);word(0x0c,980);
    word(0x14,-900);word(0x16,450);word(0x18,0);
    regs[0][0x37]=0x10;
    std::optional<TimedImuSample> sample;
    for(unsigned i=0;i<20 && !sample;++i) { advance();sample=sensor.takeSample(); }
    assert(sample && sample->newMeasurementProven && sample->earliestUs<sample->completedAtUs);
    near(sample->value.accel_m_s2[0],-1); near(sample->value.accel_m_s2[2],9.8f);
    near(sample->value.gyro_rad_s[0],-1);near(sample->value.gyro_rad_s[1],0.5f);
    // バースト中に立った通知は次のflushで消費する。
    regs[0][0x37]=0x11;
    for(unsigned i=0;i<20;++i) advance();
    assert(!sensor.takeSample());
    ImuAttitudeSource source{filterConfig()};
    auto before=*sample;
    --before.earliestUs;
    assert(!source.accept(before,false,clockUs));
    assert(source.accept(*sample,true,clockUs));
    assert(!source.accept(*sample,true,clockUs)); // 同じ校正測定の再利用禁止
    auto next=*sample; next.earliestUs+=1000;next.completedAtUs+=1000;
    assert(source.accept(next,true,clockUs+1000));
    next.earliestUs+=1000;next.completedAtUs+=1000;
    assert(source.accept(next,false,clockUs+2000));
    const auto attitude=source.attitude(clockUs+2000);
    assert(attitude.valid && attitude.fresh && attitude.receivedAtUs==next.earliestUs);
    near(attitude.rollRateRadS,0);
    assert(!source.attitude(next.earliestUs+50000).fresh);
    assert(!source.accept(next,false,clockUs+2000));
    source.invalidate();assert(!source.attitude(clockUs+2000).valid);
    // 旧版(0x0311)も軸マップを復元し、100Hz(>=10ms)時間駆動読み出しを新規測定として受理する。
    setup();regs[0][4]=0x11;regs[0][0x41]=0x21;regs[0][0x42]=3;
    I2cPort oldPort{h,{5000,true}};
    Bno055 old{oldPort,{20000,5000,true}};
    old.poll(clockUs);
    clockUs+=650000;
    std::optional<TimedImuSample> legacy;
    for(unsigned i=0;i<600;++i) {
        clockUs+=100;old.poll(clockUs);if(pending.handle) complete(&oldPort);
        legacy=old.takeSample();
        if(legacy) break;
    }
    assert(old.state()==Bno055State::Observing);
    assert(regs[0][0x41]==0x24 && regs[0][0x42]==0);
    assert(legacy && legacy->newMeasurementProven);
    // 0x0311は10ms未満の間は新規読出しを行わず、10ms経過後にのみ新規測定を確立する。
    for(unsigned i=0;i<90;++i) {
        clockUs+=100;old.poll(clockUs);
        assert(!pending.handle && !old.takeSample());
    }
    clockUs+=1000;old.poll(clockUs);assert(!pending.handle); // LegacyWait -> Data
    clockUs+=100;old.poll(clockUs);assert(pending.handle);
    complete(&oldPort);
    clockUs+=100;old.poll(clockUs);
    const auto legacy2=old.takeSample();
    assert(legacy2 && legacy2->newMeasurementProven);

    // 通信故障後は非駆動許可なしに再初期化しない。
    setup();
    I2cPort retryPort{h,{5000,true}};
    Bno055 retry{retryPort,{20000,5000,true}};
    retry.poll(clockUs);
    clockUs+=650000;retry.poll(clockUs);
    clockUs+=100;retry.poll(clockUs);
    assert(pending.handle);
    complete(&retryPort,true);
    clockUs+=100;retry.poll(clockUs);
    assert(retry.state()==Bno055State::Failed && !retry.takeSample());
    clockUs+=2000000;retry.poll(clockUs,false);
    assert(!reinits);
    retry.poll(clockUs,true);
    clockUs+=649999;retry.poll(clockUs,true);
    assert(!reinits);
    ++clockUs;retry.poll(clockUs,true);
    assert(reinits==1 && retry.state()==Bno055State::Initializing);
    for(unsigned i=0;i<500 && retry.state()!=Bno055State::Observing;++i) {
        clockUs+=100;retry.poll(clockUs,true);if(pending.handle)complete(&retryPort);
    }
    assert(retry.state()==Bno055State::Observing);
}
}
I2C_TypeDef* I2C1=&registers;
std::uint32_t __get_PRIMASK(){return primask;}
void __disable_irq(){primask=1;}
void __enable_irq(){primask=0;}
void __set_PRIMASK(std::uint32_t mask){primask=mask;}
HAL_StatusTypeDef HAL_I2C_Mem_Read_IT(I2C_HandleTypeDef* h,std::uint16_t a,std::uint16_t r,std::uint16_t m,std::uint8_t* b,std::uint16_t n)
{return begin(h,a,r,m,b,n,false);}
HAL_StatusTypeDef HAL_I2C_Mem_Write_IT(I2C_HandleTypeDef* h,std::uint16_t a,std::uint16_t r,std::uint16_t m,std::uint8_t* b,std::uint16_t n)
{return begin(h,a,r,m,b,n,true);}
void HAL_NVIC_SetPriority(int,int,int){}
void HAL_NVIC_EnableIRQ(int){++irqs;}
void HAL_NVIC_DisableIRQ(int){}
void HAL_NVIC_ClearPendingIRQ(int){}
void __DSB(){}
void __ISB(){}
void __HAL_RCC_I2C1_FORCE_RESET(){++resets;registers.SR2=stuckBus?I2C_SR2_BUSY:0;}
void __HAL_RCC_I2C1_RELEASE_RESET(){}
HAL_StatusTypeDef HAL_I2C_Master_Abort_IT(I2C_HandleTypeDef*,std::uint16_t){++aborts;return HAL_OK;}
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef*){pending={};return HAL_OK;}
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef* h){++reinits;h->State=HAL_I2C_STATE_READY;return failInit?HAL_ERROR:HAL_OK;}
extern "C" bool balancing_app_imu_recovery_allowed(){return stopped;}
std::optional<std::uint64_t> balancing::observationClockUs() noexcept {return clockUs;}
int main(int argc, char** argv)
{
    if (argc==2 && std::strcmp(argv[1],"--auto-cal")==0) {
        setup();
        I2C_HandleTypeDef h{I2C1,HAL_I2C_STATE_READY};
        ImuRuntimeConfig autoConfig{{5000,true},{20000,5000,true},filterConfig()};
        autoConfig.calibration={nullptr,nullptr,20000,true};
        assert(startImuObservation(&h,autoConfig));
        stopped=true;
        word(0x0c,980);word(0x16,90);
        balancing_f446_imu_poll();
        clockUs+=650000;
        for (unsigned i=0;i<500;++i) {
            clockUs+=100;
            balancing_f446_imu_poll();
            if (pending.handle) complete(nullptr);
            if (regs[0][0x3d]==5) regs[0][0x37]=0x11;
        }
        auto pump=[&](unsigned count,bool fresh=true) {
            for(unsigned i=0;i<count;++i) {
                clockUs+=100;
                if(fresh) regs[0][0x37]=0x11;
                balancing_f446_imu_poll();
                if(pending.handle) complete(nullptr);
            }
        };
        pump(100);
        assert(imuAttitude(clockUs).valid && imuAttitude(clockUs).fresh);
        assert(balancing_f446_request_imu_calibration());
        balancing_f446_cancel_imu_calibration();
        assert(!imuAttitude(clockUs).valid);
        pump(100);
        assert(!imuAttitude(clockUs).valid); // 明示キャンセル後は自動再開しない
        assert(balancing_f446_request_imu_calibration());
        pump(100);
        assert(imuAttitude(clockUs).valid);
        std::puts("PASS: F446 IMU stationaryThroughout=nullptr auto-calibration and cancellation");
        return 0;
    }
    testTransport();
    testAttitudeSourceFreshness();
    testBno();
    setup();
    I2C_HandleTypeDef h{I2C1,HAL_I2C_STATE_READY};
    assert(balancing_f446_imu_start(&h)); // 無効設定は正常な未起動
    balancing_f446_imu_poll();
    assert(calls==0 && irqs==0 && !imuAttitude(clockUs).valid);
    // 実行時ブリッジも構築し、実HAL callbackと同じ入口から完了させる。
    ImuRuntimeConfig config{{5000,true},{20000,5000,true},filterConfig()};
    config.calibration.verified=true;
    assert(!startImuObservation(&h,config) && irqs==0);
    config.calibration={nullptr,[](void*,std::uint64_t from,std::uint64_t to) noexcept {
        return stationary && stationarySince<=from && from<=to && to<=clockUs;
    },20000,true};
    assert(startImuObservation(&h,config));
    assert(!requestImuCalibration()); // センサ初期化中
    assert(irqs==2);
    balancing_f446_imu_poll();
    clockUs+=650000;
    for (unsigned i=0;i<500;++i) {
        clockUs+=100;
        balancing_f446_imu_poll();
        if (pending.handle) complete(nullptr);
        if (regs[0][0x3d]==5) regs[0][0x37]=0x11;
    }
    assert(calls>20);
    assert(!imuAttitude(clockUs).valid); // 実機の独立静止証明なし
    word(0x0c,980);word(0x16,90);
    auto pump=[&](unsigned count,bool fresh=true) {
        for(unsigned i=0;i<count;++i) {
            clockUs+=100;
            if(fresh) regs[0][0x37]=0x11;
            balancing_f446_imu_poll();
            if(pending.handle) complete(nullptr);
        }
    };
    assert(!requestImuCalibration());
    stationary=true;stationarySince=clockUs;
    stopped=false;assert(!requestImuCalibration());
    stopped=true;
    pump(100);assert(!imuAttitude(clockUs).valid); // 証明だけでは開始しない
    assert(requestImuCalibration() && !requestImuCalibration());
    pump(100);
    assert(imuAttitude(clockUs).valid && imuAttitude(clockUs).fresh);
    near(imuAttitude(clockUs).pitchRateRadS,0);
    // 再校正を受理した瞬間から旧姿勢は無効。
    assert(requestImuCalibration());
    assert(!imuAttitude(clockUs).valid);
    stationary=false;pump(1,false);
    stationary=true;stationarySince=clockUs;
    pump(100);assert(!imuAttitude(clockUs).valid); // 自動再開なし
    assert(requestImuCalibration());cancelImuCalibration();
    pump(100);assert(!imuAttitude(clockUs).valid);
    assert(balancing_f446_request_imu_calibration());
    balancing_f446_cancel_imu_calibration();
    pump(100);assert(!imuAttitude(clockUs).valid);
    assert(requestImuCalibration());
    stopped=false;pump(1,false);stopped=true;
    pump(100);assert(!imuAttitude(clockUs).valid);
    // 証拠窓が成立する新規データなしで期限を超えた場合も再開しない。
    pump(10,false);regs[0][0x37]=0;
    assert(requestImuCalibration());
    pump(201,false);
    pump(100);assert(!imuAttitude(clockUs).valid);
    // 再要求でバイアスを新規取得し、次の測定で推定を確立する。
    word(0x16,180);
    assert(requestImuCalibration());pump(100);
    assert(imuAttitude(clockUs).valid);
    near(imuAttitude(clockUs).pitchRateRadS,0);
    std::puts("PASS: asynchronous I2C, BNO055 DRDY, explicit stationary calibration and cancellation");
}
