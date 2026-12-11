// 独立した非駆動DWT計測候補。製品App/通信/モータ制御を起動しない。
// 実機実行には別途承認が必要。結果はデバッガからRAMで読む。
#include "stm32f446xx.h"
#include "sixbar_integration_bench.hpp"
#include "balancing/control/controller/BalanceControl.hpp"
#include "balancing/control/controller/MotorCommand.hpp"
#include <algorithm>
#include <limits>

using namespace balancing;
using namespace sixbar_bench;
using namespace std::chrono_literals;

extern "C" {
struct ProbeResult {
    std::uint32_t state, core_hz;
    CycleStats kinematics[4], schedule, spring, control;
};
volatile ProbeResult probe_result{};
void _init() {}
void _fini() {}
}

namespace {
// IRQを禁止せず、測定は1回の32bit周回未満。出力消費も測定区間に含める。
// 機構角・状態を事前構成するため、入力生成の時間を含めない。
template<class Work> bool measure(Work work,CycleStats& stats) {
    stats={std::numeric_limits<std::uint32_t>::max(),0,0,0};
    volatile float sink=0;
    for(unsigned i=0;i<128;++i){
        const auto start=DWT->CYCCNT;
        float value=0;
        if(!work(i,value))return false;
        sink=value;
        const auto n=DWT->CYCCNT-start;
        if(!n||n>std::numeric_limits<std::uint32_t>::max()-stats.total)return false;
        stats.minimum=std::min(n,stats.minimum);stats.maximum=std::max(n,stats.maximum);
        stats.total+=n;++stats.count;
    }
    (void)sink;
    return true;
}
void publish(volatile CycleStats& dst,const CycleStats& src){
    dst.minimum=src.minimum;dst.maximum=src.maximum;dst.total=src.total;dst.count=src.count;
}
[[noreturn]] void finish(std::uint32_t state){probe_result.state=state;for(;;){__NOP();}}
}

int main(){
    // リセット時のHSIを使う。PLL/Flash待機設定を変えず、GPIO/CAN/I2C/USBを起動しない。
    SystemCoreClockUpdate();
    probe_result.core_hz=SystemCoreClock;
    probe_result.state=1;
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    if(DWT->CTRL&DWT_CTRL_NOCYCCNT_Msk)finish(2);
    DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    CycleStats stats{};
    for(unsigned i=0;i<4;++i){
        if(!measureCycles(i&1,i&2,stats))finish(3);
        publish(probe_result.kinematics[i],stats);
    }
    if(!measure([](unsigned i,float& out){
        Scheduled g{};
        const float l=.201f+.198f*float(i)*(1.f/127.f);
        if(!schedule(l,l,g))return false;
        out=g.value[0]+g.value[12];return true;
    },stats))finish(4);
    publish(probe_result.schedule,stats);
    Pose poses[128]{};
    for(unsigned i=0;i<128;++i){
        const float d=.45f+.64f*float(i)*(1.f/127.f);
        if(!lookup(d,-d,false,poses[i]))finish(5);
    }
    if(!measure([&](unsigned i,float& out){
        SpringAssist a{};
        if(!springAssist(poses[i],{true,350,.263f,.1f,.27f},a))return false;
        out=a.joint1_nm+a.force_n;return true;
    },stats))finish(5);
    publish(probe_result.spring,stats);
    // 実製品の数学制御器を人工スナップショットで呼ぶ。安全状態機械や物理出力は存在しない。
    // ゲイン・PD・換算設定のverifiedはこの独立probe内だけの数学試験フラグ。
    Scheduled g{};
    if(!schedule(.3f,.3f,g))finish(6);
    BalanceControlConfig cfg{};
    cfg.lqr.verified=true;cfg.lqr.max_position_error_m=.2f;cfg.lqr.equilibrium_theta_rad=g.value[12];
    for(unsigned i=0;i<2;++i)for(unsigned j=0;j<6;++j)cfg.lqr.gain[i][j]=g.value[i*6+j];
    cfg.legPd={100,10,2,.5f,68,true};cfg.yawPi={0,0,0,true};cfg.wheelTorqueLimitNm={3,3};
    BalanceControl control{cfg};MotorCommandConfig mc{};
    for(auto& a:mc.rs06)a={1.5f,1,36,true};
    for(auto& a:mc.c620)a={.5f,1,6,true};
    MotorCommand motor{mc};
    ControlSnapshot snap{};snap.fixtureOnly=true;snap.elapsed=2000us;
    for(auto& leg:snap.legs){
        leg.mechanism.lengthM=.3f;leg.mechanism.lengthJacobianM={-.161f,.161f};
        leg.mechanism.thetaJacobian={.5f,.5f};
    }
    if(!control.initialize(snap))finish(6);
    if(!measure([&](unsigned i,float& out){
        snap.body.pitchRad=.05f*float(i)*(1.f/127.f);
        const auto r=control.compute(snap,{});
        if(!r)return false;
        const auto v=motor.evaluate(*r);
        if(v.status!=CommandStatus::Ready&&v.status!=CommandStatus::Saturated)return false;
        out=v.rs06[0].limitedMotorTorqueNm+v.c620[0].limitedCurrentA;return true;
    },stats))finish(6);
    publish(probe_result.control,stats);
    finish(100);
}
