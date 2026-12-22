#include "balancing_f446_can1_bridge.h"
#include "balancing_app_bridge.h"
#include "balancing/app/ApplicationObservation.hpp"
#include "balancing/app/F446RuntimeConfig.hpp"
#include "balancing/app/DriveExecution.hpp"
#include "balancing/device/ImuObservation.hpp"
#include "balancing/device/F446Watchdog.hpp"
#include "balancing/communication/can/PowerBoardCodec.hpp"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cstring>
#include <cstdio>
#include <limits>
#include <cmath>

using namespace balancing;
namespace {
CAN_TypeDef can1{},can2{};
TestDwtRegisters dwt{};
TestCoreDebugRegisters debug{};
std::uint32_t mask{};
unsigned starts{},filterCalls{};
std::array<unsigned,2> notifications{};
unsigned index(CAN_HandleTypeDef* h){return h->Instance==&can1?0u:1u;}
CAN_TypeDef& reg(unsigned bus){return bus==1?can1:can2;}
void advance(unsigned us){dwt.CYCCNT+=168u*us;}
bool irq(unsigned bus){return bus==1?balancing_f446_can1_capture_irq():balancing_f446_can2_capture_irq();}
unsigned pending(unsigned bus,bool motorOnly=true){
    unsigned n=0;
    for (auto& m:reg(bus).sTxMailBox) if (m.TIR&CAN_TI0R_TXRQ) {
        // Validate all motor frames at the register boundary, not using the same Codec.
        if (bus==1) {
            assert(m.TIR&CAN_TI0R_IDE);
            const auto id=m.TIR>>3u;
            assert((id>>24u)==4u && ((id>>8u)&0xffu)==0x5a);
            assert((id&0xffu)>=11 && (id&0xffu)<=14);
            assert(m.TDTR==8 && m.TDLR==0 && m.TDHR==0);
            ++n;
        } else if (!(m.TIR&CAN_TI0R_IDE)) {
            assert((m.TIR>>21u)==0x200 && m.TDTR==8 && !m.TDLR && !m.TDHR);
            ++n;
        } else {
            // Diagnostic/remote response only; no power request frames.
            const auto id=m.TIR>>3u;
            assert(id==0x08804c06u || (id>=0x0cc04c01u && id<=0x0cc04c0au) ||
                (id>=0x04c04c20u && id<=0x04c04c22u));
            if(!motorOnly)++n;
        }
    }
    return n;
}
void own(){
    for(unsigned bus:{1u,2u}) for(unsigned i=0;i<3;++i)
        if(reg(bus).sTxMailBox[i].TIR&CAN_TI0R_TXRQ) reg(bus).TSR.bits&=~(CAN_TSR_TME0<<i);
    (void)pending(1);(void)pending(2,false);
}
void finish(unsigned bus,bool sent=true){
    auto& r=reg(bus);
    for(unsigned i=0;i<3;++i) if(r.sTxMailBox[i].TIR&CAN_TI0R_TXRQ){
        r.sTxMailBox[i].TIR&=~CAN_TI0R_TXRQ;
        r.TSR.bits|=(CAN_TSR_TME0<<i)|((CAN_TSR_RQCP0|(sent?CAN_TSR_TXOK0:CAN_TSR_TERR0))<<(8*i));
    }
    assert(irq(bus));
}
void resetReport(unsigned motor){
    const std::uint32_t id=(2u<<24u)|(motor<<8u)|0x5au;
    can1.sFIFOMailBox[0]={(id<<3u)|CAN_RI0R_IDE,8,0,0};
    can1.RF0R.count=1;
    assert(irq(1));
}
void rx2(std::uint32_t id,unsigned dlc,std::uint32_t low=0){
    can2.sFIFOMailBox[0]={(id<<3u)|CAN_RI0R_IDE,dlc,low,0};
    can2.RF0R.count=1;
    assert(irq(2));
}
void tick(unsigned seq,bool collect=true,unsigned dt=2000){
    advance(dt);balancing_app_begin_control_tick(seq);
    if(collect)balancing_f446_can_service();
    balancing_app_control_tick();own();
}
StopOutputSummary summary(){return applicationObservation()->stopOutput;}

// Deliberately give the unbound runtime otherwise valid mathematical inputs.
// No CAN owner exists. The upstream readiness flags cannot substitute for it.
void testUnboundDriveGate(){
    StateEstimatorConfig ec{};
    for(auto& leg:ec.legs){
        leg.motor={{0,0},{0,0},{1,1},1,1,true};
        leg.fixture={.2f,.15f,.15f,.25f,.25f,.02f,.01f,-1};
    }
    ec.wheels={{{.1f,10,1,true},{.1f,10,-1,true}}};
    BalanceControlConfig bc{};
    bc.lqr.verified=true;bc.lqr.max_position_error_m=.2f;
    bc.lqr.gain[LqrWheelTotal][LqrPitch]=2;
    bc.legPd={100,10,2,.5f,4,true};
    bc.yawPi={3,4,2,true};bc.wheelTorqueLimitNm={5,5};
    MotorCommandConfig mc{};
    for(auto& a:mc.rs06)a={1,1,4,true};
    mc.c620={{{.5f,1,10,true},{.5f,-1,10,true}}};
    StateEstimator estimator{ec};BalanceControl control{bc};
    MotorCommand converter{mc};RobotSequence seq{{200000,true}};
    ControlCycle cycle{estimator,seq,control,converter};
    RemoteControlService remote{};DriveRuntimeExecution runtime;
    ApplicationObservation obs{};DriveExecutionResult result{};
    std::array<C620Motor,2> wheels{C620Motor{{4000,true}},C620Motor{{4000,true}}};
    assert(!runtime.bound());
    for(unsigned n=1;n<=3;++n){
        const auto now=2000ull*n;
        ControlTickInput tick{};
        tick.firstElapsed=std::chrono::microseconds{2000};
        tick.operations.arm=true;
        tick.interlocks={true,true,true,true,true,true,MechanismSafety::Safe};
        tick.observations.imu={now,.1f,0,0,0,0,true,true};
        tick.observations.motors.sampledAtUs=now;
        for(unsigned i=0;i<4;++i){
            auto& a=tick.observations.motors.rs06[i];
            a.latest=Rs06FeedbackSample{Rs06StateReport{static_cast<std::uint8_t>(i+1),0xa6,
                Rs06Report::Status,Rs06Mode::Running,0,-1.57079632679f,0,0,30},now};
            a.fresh=true;
        }
        for(unsigned i=0;i<2;++i){
            wheels[i].onFeedback(C620Feedback{static_cast<std::uint8_t>(i+1),1000,0,0,30},now);
            tick.observations.motors.c620[i]=wheels[i].feedback(now);
        }
        tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
        runtime.step(cycle,seq,remote,obs,tick,result);
        assert(result.control.estimate);
        assert(result.control.sequence.state==RobotState::Disarmed);
        assert(result.control.sequence.armSession==0);
        assert(result.control.sequence.desiredMotorState==DesiredMotorState::StopAll);
        assert(!result.control.mathematicalTorques && !result.control.motorCommandPreview);
        assert(result.outputInhibited && !result.frames);
    }
}
}
TestDwtRegisters* DWT=&dwt;
TestCoreDebugRegisters* CoreDebug=&debug;
CAN_TypeDef* CAN1=&can1;
CAN_TypeDef* CAN2=&can2;
std::uint32_t SystemCoreClock=168000000u;
std::uint32_t __get_PRIMASK(){return mask;}
void __disable_irq(){mask=1;}
void __enable_irq(){mask=0;}
void __set_PRIMASK(std::uint32_t v){mask=v;}
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef* h,const CAN_FilterTypeDef* f){
    assert(h->State==HAL_CAN_STATE_READY && (f->FilterBank<14)==(index(h)==0));
    ++filterCalls;return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef* h){++starts;h->State=HAL_CAN_STATE_LISTENING;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef* h){h->State=HAL_CAN_STATE_READY;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef* h,std::uint32_t value){notifications[index(h)]=value;return HAL_OK;}
void __HAL_CAN_DISABLE_IT(CAN_HandleTypeDef* h,std::uint32_t value){notifications[index(h)]&=~value;}
ImuAttitude balancing::imuAttitude(std::uint64_t) noexcept{return {};}

int main(int argc,char** argv){
    assert(argc==2);
    const char* mode=argv[1];
    if (!std::strcmp(mode,"--readiness")) {
        testUnboundDriveGate();
        using I=ArmReadinessIssue;
        assert(validRuntimeConnections(productionRuntimeConfig));
        assert(!productionRuntimeConfig.selfDefinedCan2 &&
               !productionRuntimeConfig.motors.stopOutput.enabled &&
               !productionRuntimeConfig.imu.port.verified &&
               !productionRuntimeConfig.usbHost.verified &&
               !productionRuntimeConfig.watchdog.enabled);
        F446RuntimeConfig board{};
        board.selfDefinedCan2=true;
        assert(!validRuntimeConnections(board));
        board.application.communication={200000,100000,20000,20,1000,4,0xCA2u,false};
        assert(validRuntimeConnections(board));
        board.motors.stopOutput={true,true};
        assert(!validRuntimeConnections(board));
        board.motors.rs06MappingVerified=true;
        board.motors.rs06={{11,12,13,14},0x5a};
        assert(validRuntimeConnections(board));
        board.application.communication.allowMockPowerRequests=true;
        assert(!validRuntimeConnections(board));
        board.application.communication.allowMockPowerRequests=false;
        board.imu.filter.verified=true;
        assert(!validRuntimeConnections(board));
        board.imu.port={5000,true};
        assert(!validRuntimeConnections(board));
        board.imu.sensor={30000,10000,true};
        board.imu.filter.verified=true;
        board.imu.calibration={nullptr,nullptr,20000,true};
        assert(validRuntimeConnections(board));
        board.imu.calibration.sessionTimeoutUs=0;
        assert(!validRuntimeConnections(board));
        board.imu.calibration={};
        assert(validRuntimeConnections(board));
        board.usbBoard.verified=true;
        assert(!validRuntimeConnections(board));
        board.usbBoard={nullptr,[](void*,bool) noexcept{return true;},100000,10000,7,true};
        board.usbHost={0x1234,0x5678,3,0x81,64,1,4,10000,true};
        board.application.usb={{1,4,{1,0,128,255,false,1},{2,0,128,255,false,1},
                                {3,1},{3,2},true},50000,100000,100000};
        assert(validRuntimeConnections(board));
        board.usbHost.reportLength=5;
        assert(!validRuntimeConnections(board));
        board.usbHost.reportLength=4;
        board.usbBoard.setVbus=nullptr;
        assert(!validRuntimeConnections(board));
        board.usbHost={};
        board.usbBoard={};
        board.application.watchdog.verified=true;
        assert(!validRuntimeConnections(board));
        const auto bits=[](I v){return static_cast<std::uint32_t>(v);};
        assert(bits(inspectArmConfiguration({}))==(((1u<<17)-1u)|(1u<<21)));
        DriveControlConfig cfg{};
        cfg.arm={100000,true};
        for(auto& leg:cfg.estimator.legs){
            leg.motor={{0,0},{0,0},{1,-1},16,24,true};
            leg.fixture={0.1f,0.1f,0.1f,0.2f,0.2f,0.01f,0.01f,1};
        }
        for(auto& wheel:cfg.estimator.wheels) wheel={0.1f,19,1,true};
        cfg.controller.lqr.verified=true;cfg.controller.lqr.max_position_error_m=1;
        cfg.controller.legPd={1,1,1,1,1,true};
        cfg.controller.yawPi={1,1,1,true};
        cfg.controller.wheelTorqueLimitNm={1,1};
        for(unsigned i=0;i<4;++i) cfg.converter.rs06[i]={1.5f,i%2?-1.0f:1.0f,1,true};
        for(auto& axis:cfg.converter.c620) axis={1,1,1,true};
        assert(inspectArmConfiguration(cfg)==I::DrivePathUnavailable);
        const auto check=[&](const DriveControlConfig& c,I expected){
            assert(inspectArmConfiguration(c)==(I::DrivePathUnavailable|expected));
        };
        auto bad=cfg;bad.arm.durationUs=0;check(bad,I::ArmDeadline);
        for(unsigned i=0;i<2;++i){
            bad=cfg;bad.estimator.legs[i].motor.direction[0]=0;
            check(bad,i?I::RightLegCalibration:I::LeftLegCalibration);
            bad=cfg;bad.estimator.legs[i].fixture.branch=0;
            check(bad,i?I::RightLegGeometry:I::LeftLegGeometry);
            // 候補の数学形式は有効でも、実機幾何の認定にはならない。
            bad=cfg;bad.estimator.legs[i].model=LegGeometryModel::CadSixbarCandidate;
            check(bad,i?I::RightLegGeometry:I::LeftLegGeometry);
            bad=cfg;bad.estimator.wheels[i].wheelRadiusM=0;
            check(bad,i?I::RightWheelCalibration:I::LeftWheelCalibration);
            bad=cfg;bad.converter.c620[i].maxAbsCurrentA=21;
            check(bad,i?I::RightWheelConversion:I::LeftWheelConversion);
        }
        for(unsigned i=0;i<4;++i){
            bad=cfg;bad.converter.rs06[i].verified=false;
            check(bad,static_cast<I>(1u<<(11+i)));
        }
        bad=cfg;bad.controller.lqr.gain[0][0]=std::numeric_limits<float>::quiet_NaN();check(bad,I::Lqr);
        bad=cfg;bad.controller.legPd.length_kp_n_m=-1;check(bad,I::LegPd);
        bad=cfg;bad.controller.legPd.gravity_feedforward_n=-1;check(bad,I::LegPd);
        bad=cfg;bad.controller.yawPi.integral_limit_nm=-1;check(bad,I::YawPi);
        bad=cfg;bad.controller.wheelTorqueLimitNm[0]=0;check(bad,I::WheelTorqueLimits);
        bad=cfg;bad.converter.rs06[1].motorDirection=1;check(bad,I::LeftLegBConversion);
        bad=cfg;bad.converter.rs06[2].motorRevsPerJointRev=2;check(bad,I::RightLegAConversion);
        bad=cfg;bad.converter.c620[1].currentDirection=-1;check(bad,I::RightWheelConversion);
        bad=cfg;bad.controller.wheelTorqueLimitNm[0]=2;check(bad,I::WheelTorqueLimits);
        bad=cfg;bad.controller.gasCylinder.installed=true;check(bad,I::GasCylinder);
        bad=cfg;bad.estimator.jointRanges=std::array<JointRange,4>{{{-1.0f,1.0f,true},{-1.0f,1.0f,true},{-1.0f,1.0f,true},{-1.0f,1.0f,true}}};
        assert(inspectArmConfiguration(bad)==I::DrivePathUnavailable);
        (*bad.estimator.jointRanges)[1].verified=false;check(bad,I::LeftLegCalibration);
        (*bad.estimator.jointRanges)[1]={-1.0f,1.0f,true};
        (*bad.estimator.jointRanges)[2].lowerRad=1.0f;check(bad,I::RightLegCalibration);
        bad=cfg;bad.converter.rs06[0].motorRevsPerJointRev=1.5f*(1.0f+5e-6f);
        assert(inspectArmConfiguration(bad)==I::DrivePathUnavailable);
        bad=cfg;bad.controller.wheelTorqueLimitNm[0]=1.0f*(1.0f+5e-6f);
        assert(inspectArmConfiguration(bad)==I::DrivePathUnavailable);
        MotorObservationConfig motors{{{11,12,13,14},0x5a},true,{{{1000,true},{1000,true}}},{}};
        assert(inspectArmMotorConfiguration(motors,true)==I::None);
        assert(inspectArmMotorConfiguration(motors,false)==I::Can2NotConfigured);
        auto m=motors;m.rs06.motorIds[1]=11;assert(inspectArmMotorConfiguration(m,true)==I::Rs06Mapping);
        m=motors;m.wheelContinuity[0].maxCaptureGapUs=0;
        assert(inspectArmMotorConfiguration(m,true)==I::LeftWheelContinuity);
        m=motors;m.wheelContinuity[1].maxCaptureGapUs=20001;
        assert(inspectArmMotorConfiguration(m,true)==I::RightWheelContinuity);
        ApplicationObservation obs{};
        assert(bits(inspectArmObservations(obs))&bits(I::NoCycleObservation));
        obs.motors.emplace();obs.timing.sample_valid=true;obs.cycle.emplace();
        obs.motors->rs06MappingVerified=true;obs.imu.valid=true;obs.imu.fresh=true;
        obs.power.ready=true;obs.cycle->estimate.emplace();
        for(auto& a:obs.motors->motors.rs06){a.latest.emplace();a.fresh=true;}
        for(auto& a:obs.motors->motors.c620){
            a.latest.emplace();a.fresh=true;a.position.emplace();a.continuity=C620ContinuityStatus::Continuous;
        }
        assert(inspectArmObservations(obs)==I::MechanismUnverified);
        obs.imu.fresh=false;assert(inspectArmObservations(obs)==(I::MechanismUnverified|I::ImuUnavailable));
        obs.imu.fresh=true;obs.motors->motors.c620[1].position.reset();
        assert(inspectArmObservations(obs)==(I::MechanismUnverified|I::MotorsUnavailable));
        obs.motors->motors.c620[1].position.emplace();obs.power.ready=false;
        assert(inspectArmObservations(obs)==(I::MechanismUnverified|I::PowerUnavailable));
        obs.power.ready=true;obs.cycle->estimate.reset();
        assert(inspectArmObservations(obs)==(I::MechanismUnverified|I::EstimateUnavailable));
        obs.cycle->estimate.emplace();obs.cycle->sequence.state=RobotState::Fault;obs.fault.emplace();
        assert(inspectArmObservations(obs)==(I::MechanismUnverified|I::FaultActive|I::NotDisarmed));
        std::puts("PASS: static ARM readiness single missing item and dynamic observation diagnostics");
        return 0;
    }
    CAN_HandleTypeDef h1{CAN1,HAL_CAN_STATE_READY},h2{CAN2,HAL_CAN_STATE_READY};
    MotorObservationConfig cfg{{{11,12,13,14},0x5a},true,{}, {true,true}};
    const bool reportMode=!std::strcmp(mode,"--report");
    if (reportMode) cfg.periodicReport={{0xa1,0xb2,0xc3,0xd4,0xe5,0xf6,1,0x77},20000,true};
    if(!std::strcmp(mode,"--default")){
        assert(!resetApplicationWheelReference());
        assert(balancing_app_init());
        assert(balancing_f446_can_start(&h1,&h2));
        for(unsigned i=1;i<10;++i){tick(i);balancing_app_poll();own();}
        assert(!summary().enabled && !pending(1) && !pending(2,false));
        assert(!resetApplicationWheelReference());
        assert(!requestRs06PeriodicReports());
        assert(rs06PeriodicReportSetupState()==Rs06ReportSetupState::Idle);
        assert(!startCanObservation(&h1,&h2,cfg,true));
        return 0;
    }
    if(!std::strcmp(mode,"--boot-silence")){
        // 製品の固定設定（productionRuntimeConfig）で起動し、10秒相当を回す。
        // 両バスから受信が届き続けても、利用者の明示操作なしにはCAN1・CAN2へ
        // 一切送信しないこと（初回通電の「受信のみ」前提）を、レジスタ境界で確認する。
        // 一度でも載せたフレームはTXRQが残るため、最後に数えれば取りこぼさない。
        assert(!resetApplicationWheelReference());
        assert(balancing_app_init());
        assert(balancing_f446_can_start(&h1,&h2));
        for(unsigned i=1;i<=5000;++i){
            // RS06の報告（任意のモータID）とC620の報告を毎周期流す。
            resetReport(1u+(i%4u));
            rx2(0x201u,8u);
            tick(i);balancing_app_poll();own();
            assert(!pending(1) && !pending(2,false));
        }
        assert(!summary().enabled && !pending(1) && !pending(2,false));
        assert(applicationObservation()->cycle->sequence.state==RobotState::Disarmed);
        // 受信は実際に処理されている（無送信は入力が無かったためではない）。
        BF446Can1Snapshot s1{};BF446Can2Snapshot s2{};
        assert(balancing_f446_can1_snapshot(&s1) && balancing_f446_can2_snapshot(&s2));
        assert(s1.rx_frames>=4000u && s2.rx_frames>=4000u);
        assert(!s1.bus_off && !s2.bus_off);
        std::puts("PASS: boot silence on both buses with traffic");
        return 0;
    }
    const bool collision=!std::strcmp(mode,"--collision");
    Can2ObservationProfile profile{};
    profile.communication={200000,100000,20000,20,1000,4,collision?0xD001u:0xCA2u,false};
    profile.operatorConfig={100000,20000,2.0f,3.0f,0.01f,0.01f,1.0f,1.0f,true};
    unsigned watchdog=0;
    profile.watchdog={&watchdog,[](void* c) noexcept{++*static_cast<unsigned*>(c);return true;},true};
    assert(initializeCan2Observation(profile));
    if(collision){
        assert(!startCanObservation(&h1,&h2,cfg,true) && !starts && !filterCalls);
        return 0;
    }
    auto bad=cfg;bad.stopOutput.verified=false;
    assert(!startCanObservation(&h1,&h2,bad,true));
    bad=cfg;bad.rs06MappingVerified=false;
    assert(!startCanObservation(&h1,&h2,bad,true));
    bad=cfg;bad.rs06.motorIds[1]=11;
    assert(!startCanObservation(&h1,&h2,bad,true));
    bad=cfg;bad.rs06.motorIds[0]=0;
    assert(!startCanObservation(&h1,&h2,bad,true));
    assert(!startCanObservation(&h2,&h1,cfg,true));
    assert(!startCanObservation(&h1,&h2,cfg,false));
    assert(!starts&&!filterCalls);
    if (reportMode) {
        bad=cfg;bad.periodicReport.enablePayload[6]=0;
        assert(!startCanObservation(&h1,&h2,bad,true));
        bad=cfg;bad.stopOutput.enabled=false;
        assert(!startCanObservation(&h1,&h2,bad,true));
    }
    assert(startCanObservation(&h1,&h2,cfg,true));
    assert(!requestRs06PeriodicReports()); // 停止確認前
    const auto configIssues=applicationObservation()->armReadiness.configuration;
    assert((static_cast<std::uint32_t>(configIssues)&static_cast<std::uint32_t>(ArmReadinessIssue::Rs06Mapping))==0);
    assert((static_cast<std::uint32_t>(configIssues)&static_cast<std::uint32_t>(ArmReadinessIssue::DrivePathUnavailable))!=0);
    assert(!startCanObservation(&h1,&h2,cfg,true));
    assert(!startCanObservation(&h1,&h2,{},true));
    balancing_app_poll();own();assert(!pending(1)&&!pending(2));
    // No collection / no fresh TIM7 evidence must not generate output.
    balancing_app_control_tick();assert(!pending(1)&&!pending(2));
    tick(1);
    assert(pending(1)==3 && pending(2)==1 && watchdog==1);
    assert(summary().enabled && summary().zeroQueued==1 && summary().zeroAccepted==1 && !summary().zeroSent);
    if(!std::strcmp(mode,"--retry")){
        // Failed stops must not be counted as delivered, even with fresh Reset feedback.
        advance(100);finish(1,false);finish(2);
        for (unsigned id=11;id<=14;++id) resetReport(id);
        tick(2);
        assert(pending(1)==3 && summary().rs06[0].stopPending &&
               summary().rs06[0].stopTxFailed && !summary().rs06[0].disableConfirmed);
        assert(applicationObservation()->cycle->sequence.state==RobotState::Fault);
        // A terminal for the wrong bus / old zero token cannot change its count.
        drive_runtime::onTxTerminal(CanBus::Can1,{2,0xD001u},CanTxOutcome::Sent,*observationClockUs());
        drive_runtime::onTxTerminal(CanBus::Can2,{1,0xD001u},CanTxOutcome::Sent,*observationClockUs());
        advance(100);finish(1);finish(2);
        tick(3);
        assert(pending(1)==1 && summary().zeroSent==2);
        advance(100);finish(1);finish(2);
        advance(100);
        for (unsigned id=11;id<=14;++id) resetReport(id);
        tick(4);
        assert(!pending(1));
        for (const auto& status:summary().rs06)
            assert(!status.stopPending && !status.stopTxFailed && status.disableConfirmed);
        assert(applicationObservation()->cycle->sequence.state==RobotState::Fault);
        return 0;
    }
    if(!std::strcmp(mode,"--timing")){
        // A new generation may be queued, but must not be accepted before the old terminal.
        tick(2);
        assert(summary().zeroQueued==2 && summary().zeroAccepted==1 && summary().zeroSent==0);
        tick(3);
        assert(summary().zeroQueued==3 && summary().zeroDropped==1);
        // Expiration at the exact deadline drops the latest pending frame.
        advance(2000);balancing_app_poll();own();
        finish(2);finish(1);
        tick(4);
        assert(summary().zeroSent==1 && summary().zeroDropped==2 && summary().zeroAccepted==2);
        const auto n=summary().zeroQueued;
        tick(4);assert(summary().zeroQueued==n);
        tick(6);assert(summary().zeroQueued==n+1); // 欠落後も新規ゼロを送る
        tick(7,false);assert(summary().zeroQueued==n+1);
        tick(8);assert(summary().zeroQueued==n+2); // 過去の周期を後追いしない
        tick(9);assert(summary().zeroQueued==n+3);
        assert(watchdog<9);
        return 0;
    }
    advance(100);finish(1);finish(2);
    // Terminal IRQ alone cannot send or update IWDG.
    assert(watchdog==1 && !pending(1)&&!pending(2));
    tick(2);
    assert(pending(1)==1 && pending(2)==1 && summary().zeroSent==1);
    advance(100);finish(1);finish(2);
    tick(3);
    assert(!pending(1)&&pending(2)==1 && summary().zeroSent==2);
    for(const auto& status:summary().rs06) assert(!status.stopPending && !status.disableConfirmed);
    if (!std::strcmp(mode,"--six-axis-endurance")) {
        // 10秒の連続模擬通信。RS06は4ms、C620は2msごとに異なる値を
        // IRQから回収する。通常FWの停止専用経路は常に0x200ゼロのみ。
        // 周期・IDはホストfixtureであり、実機の送信設定ではない。
        std::array<std::uint64_t,6> stamps{};
        std::array<unsigned,6> raw{};
        const auto initial=summary().zeroSent;
        for(unsigned n=4;n<5004;++n){
            advance(100);finish(1);finish(2);
            unsigned spent=100;
            if(n%2==0){
                for(unsigned i=0;i<4;++i){
                    advance(10);spent+=10;stamps[i]=*observationClockUs();
                    raw[i]=0x7000u+((n+i*257u)%4096u);
                    const auto id=(2u<<24)|((11u+i)<<8)|0x5au;
                    const auto low=(raw[i]>>8)|((raw[i]&255u)<<8)|0x00800000u;
                    can1.sFIFOMailBox[0]={(id<<3)|CAN_RI0R_IDE,8,low,0x2c010080u};
                    can1.RF0R.count=1;assert(irq(1));
                }
            }
            for(unsigned i=0;i<2;++i){
                advance(10);spent+=10;stamps[4+i]=*observationClockUs();
                raw[4+i]=(1000u+n+i*2048u)%8192u;
                const auto low=(raw[4+i]>>8)|((raw[4+i]&255u)<<8)|0x01000000u;
                can2.sFIFOMailBox[0]={(0x201u+i)<<21,8,low,0x001e0000u};
                can2.RF0R.count=1;assert(irq(2));
            }
            tick(n,true,2000-spent);
            const auto snap=motorObservation();
            assert(snap);
            for(unsigned i=0;i<4;++i){
                const auto& a=snap->motors.rs06[i];
                assert(a.latest&&a.fresh&&a.latest->receivedAtUs==stamps[i]);
                assert(a.latest->report.motorId==11u+i);
                const double expected=(double(raw[i])/65535.*2.-1.)*12.566370614359172;
                assert(std::abs(a.latest->report.angleRad-expected)<1e-5);
                assert(summary().rs06[i].disableConfirmed);
            }
            for(unsigned i=0;i<2;++i){
                const auto& a=snap->motors.c620[i];
                assert(a.latest&&a.fresh&&a.latest->receivedAtUs==stamps[4+i]);
                assert(a.latest->report.motorId==1u+i&&a.latest->report.encoderRaw==raw[4+i]);
                assert(!a.position);
            }
            const auto o=applicationObservation();
            assert(o&&o->cycle&&o->cycle->sequence.state==RobotState::Disarmed);
            assert(o->cycle->sequence.desiredMotorState==DesiredMotorState::StopAll);
            assert(!o->cycle->motorCommandPreview&&!o->cycle->estimate);
            assert(!pending(1)&&pending(2)==1);
            assert(summary().zeroSent==initial+n-3);
        }
        // 6軸通信が続いた後でCAN1 RX欠落を注入。正常な後続報告で
        // 異常を隠さずFAULT保持、車輪ゼロを継続。物理停止は証明しない。
        advance(100);finish(2);
        can1.RF0R.flags=CAN_RF0R_FOVR0;assert(irq(1));
        tick(5004,true,1900);
        assert(applicationObservation()->cycle->sequence.state==RobotState::Fault);
        assert(pending(2)==1);
        advance(100);finish(1);finish(2);
        tick(5005,true,1900);
        advance(100);finish(1);finish(2);
        advance(100);
        for(unsigned id=11;id<=14;++id)resetReport(id);
        tick(5006,true,1800);
        assert(applicationObservation()->cycle->sequence.state==RobotState::Fault);
        assert(applicationObservation()->cycle->sequence.desiredMotorState==DesiredMotorState::StopAll);
        assert(!applicationObservation()->cycle->motorCommandPreview&&pending(2)==1);
        std::puts("PASS: 5000 stop-only cycles, six-axis independent RX, zero delivery, RX-loss fault");
        return 0;
    }
    if (!std::strcmp(mode,"--six-axis-observation")) {
        // 実機のID・角度・通信周期は未確認。ここでは通常FWの停止専用
        // 経路で6軸を同時期に観測し、異なる報告を混同しないことを検証する。
        advance(100);finish(2);
        std::array<std::uint64_t,6> stamps{};
        for(unsigned i=0;i<4;++i){
            advance(10);stamps[i]=*observationClockUs();
            const unsigned raw=0x7000u+i*0x0100u;
            const std::uint32_t id=(2u<<24)|((11u+i)<<8)|0x5au;
            const std::uint32_t low=(raw>>8)|((raw&255u)<<8)|0x00800000u;
            can1.sFIFOMailBox[0]={(id<<3)|CAN_RI0R_IDE,8,low,0x2c010080u};
            can1.RF0R.count=1;assert(irq(1));
        }
        for(unsigned i=0;i<2;++i){
            advance(10);stamps[4+i]=*observationClockUs();
            const unsigned raw=0x1000u+i*0x0100u;
            const std::uint32_t low=(raw>>8)|((raw&255u)<<8)|0x01000000u;
            can2.sFIFOMailBox[0]={(0x201u+i)<<21,8,low,0x001e0000u};
            can2.RF0R.count=1;assert(irq(2));
        }
        tick(4,true,1800);
        const auto snapshot=motorObservation();
        assert(snapshot);
        for(unsigned i=0;i<4;++i){
            const auto& a=snapshot->motors.rs06[i];
            assert(a.fresh&&a.latest&&a.latest->receivedAtUs==stamps[i]);
            assert(a.latest->report.motorId==11u+i&&a.latest->report.mode==Rs06Mode::Reset);
            const double expected=(double(0x7000u+i*0x0100u)/65535.*2.-1.)*12.566370614359172;
            assert(std::abs(a.latest->report.angleRad-expected)<1e-5);
            assert(summary().rs06[i].disableConfirmed);
        }
        for(unsigned i=0;i<2;++i){
            const auto& a=snapshot->motors.c620[i];
            assert(a.fresh&&a.latest&&a.latest->receivedAtUs==stamps[4+i]);
            assert(a.latest->report.motorId==1u+i&&a.latest->report.encoderRaw==0x1000u+i*0x0100u);
            assert(a.latest->report.rpm==1);
            // 連続性の実機条件を設定していない。生値は取得できても位置は認定しない。
            assert(!a.position&&a.continuity==C620ContinuityStatus::Unverified);
        }
        // 6軸の報告が揃っても推定・駆動の認定は行わない。通常FWの停止
        // フレーム以外をpending()が拒否することも含めて境界を検査する。
        const auto observation=applicationObservation();
        assert(observation&&observation->cycle&&observation->motors);
        assert(observation->cycle->sequence.desiredMotorState==DesiredMotorState::StopAll);
        assert(!observation->cycle->motorCommandPreview&&!observation->cycle->estimate);
        assert(!pending(1)&&pending(2)==1);
        std::puts("PASS: production six-axis raw observation, separate timestamps, unverified continuity and stop-only output");
        return 0;
    }
    if (reportMode) {
        advance(100);
        for (unsigned id=11;id<=14;++id) resetReport(id);
        balancing_f446_can_poll();
        assert(rs06PeriodicReportSetupState()==Rs06ReportSetupState::Idle);
        assert(!pending(1)); // verifiedでも自動送信しない
        assert(requestRs06PeriodicReports() && !requestRs06PeriodicReports());
        for(unsigned id=11;id<=14;++id) {
            balancing_f446_can_poll();
            unsigned count=0;
            for(unsigned i=0;i<3;++i) {
                auto& m=can1.sTxMailBox[i];
                if(!(m.TIR&CAN_TI0R_TXRQ)) continue;
                ++count;
                assert((m.TIR>>3u)==(0x18005a00u|id) && m.TDTR==8u);
                assert(m.TDLR==0xd4c3b2a1u && m.TDHR==0x7701f6e5u);
                can1.TSR.bits&=~(CAN_TSR_TME0<<i);
            }
            assert(count==1 && rs06PeriodicReportSetupState()==Rs06ReportSetupState::Pending);
            advance(100);finish(1);
        }
        balancing_f446_can_poll();
        assert(rs06PeriodicReportSetupState()==Rs06ReportSetupState::Sent && !pending(1));
        // 送信完了だけで新しい定期報告を捏造しない。
        balancing_f446_can_service();
        for (const auto& axis:motorObservation()->motors.rs06)
            assert(axis.latest && axis.latest->report.report==Rs06Report::Status);
        assert(requestRs06PeriodicReports());
        balancing_f446_can_poll();
        for(unsigned i=0;i<3;++i)
            if(can1.sTxMailBox[i].TIR&CAN_TI0R_TXRQ) can1.TSR.bits&=~(CAN_TSR_TME0<<i);
        // 期限到達で中止要求。遅れてTXOKが届いてもSentにしない。
        advance(20000);balancing_f446_can_poll();
        assert(rs06PeriodicReportSetupState()==Rs06ReportSetupState::Failed);
        assert(!requestRs06PeriodicReports());
        finish(1);balancing_f446_can_poll();
        assert(rs06PeriodicReportSetupState()==Rs06ReportSetupState::Failed && !pending(1));
        // 新しい明示要求は可能。CAN1 RX欠落で取消して自動再開しない。
        advance(100);
        for(unsigned id=11;id<=14;++id) resetReport(id);
        balancing_f446_can_poll();
        assert(requestRs06PeriodicReports());
        balancing_f446_can_poll();
        for(unsigned i=0;i<3;++i)
            if(can1.sTxMailBox[i].TIR&CAN_TI0R_TXRQ) can1.TSR.bits&=~(CAN_TSR_TME0<<i);
        can1.RF0R.flags=CAN_RF0R_FOVR0;assert(irq(1));
        balancing_f446_can_poll();
        assert(rs06PeriodicReportSetupState()==Rs06ReportSetupState::Failed);
        finish(1);balancing_f446_can_poll();
        assert(!pending(1) && rs06PeriodicReportSetupState()==Rs06ReportSetupState::Failed);
        // 欠落と同一時刻の旧Resetでは要求を受理しない。
        for(unsigned id=11;id<=14;++id) resetReport(id);
        balancing_f446_can_poll();
        assert(!requestRs06PeriodicReports());
        advance(1);
        for(unsigned id=11;id<=14;++id) resetReport(id);
        balancing_f446_can_poll();
        assert(requestRs06PeriodicReports());
        std::puts("PASS: explicit Type24 configuration and cancellation in stop-only runtime");
        return 0;
    }
    // User operation requests do not enable any motor; diagnostic may share one mailbox.
    rx2(0x0880c405u,3,0x00010100u);rx2(0x0880c402u,2,0x0200u);
    advance(100);finish(2);
    tick(4);balancing_app_poll();own();
    assert(pending(2)==1 && pending(2,false)<=2);
    assert(applicationObservation()->cycle->sequence.desiredMotorState==DesiredMotorState::StopAll);
    if(!std::strcmp(mode,"--faults")){
        advance(100);finish(2,false);
        tick(5);
        assert(summary().zeroFailed==1);
        assert(summary().outputFaults==FaultFlags::ExternalFault);
        assert(applicationObservation()->cycle->sequence.state==RobotState::Fault);
        // Bus-off and RX loss are observed by the existing device service, not hidden by zeros.
        can2.ESR=CAN_ESR_BOFF;can1.RF0R.flags=CAN_RF0R_FOVR0;
        assert(irq(1)&&irq(2));
        tick(6);
        assert(applicationObservation()->motors->can2BusOff);
        assert(applicationObservation()->fault);
        can2.ESR=0;
        assert(irq(2));
        advance(100);finish(2);
        tick(7);
        assert(!applicationObservation()->motors->can2BusOff);
        // 停止専用の実コードでも駆動設定・IMU・車輪連続性なしで明示解除可能。
        // 新しい電源ON、全軸Reset、FAULT後の新規ゼロ送信終端を揃える。
        using namespace balancing::protocol;
        advance(100);finish(1);finish(2);
        advance(100);
        for(unsigned id=11;id<=14;++id) resetReport(id);
        const auto power=encodePowerStatus({WirePowerState::On,0,0,0});
        assert(power);
        rx2(power->id,power->dlc,power->data[0]);
        tick(8,true,1700);
        assert(applicationObservation()->cycle->sequence.state==RobotState::Fault);
        advance(100);finish(1);finish(2);
        advance(3500); // < 6000us(3周期)以内のゼロ送達証跡で解除を許可する
        rx2(0x0880c404u,2,0x0300u);
        tick(9,true,1700);
        const auto cleared=applicationObservation();
        assert(cleared->cycle->sequence.state==RobotState::Disarmed);
        assert(!cleared->fault && !cleared->cycle->estimate && !cleared->cycle->motorCommandPreview);
        advance(100);finish(2);
        rx2(0x0880c402u,2,0x0400u);
        tick(10,true,1800);
        assert(applicationObservation()->cycle->sequence.state==RobotState::Disarmed);
    }
    assert(!pending(1));
    assert(applicationObservation()->cycle->sequence.desiredMotorState==DesiredMotorState::StopAll);
    assert(!applicationObservation()->cycle->motorCommandPreview);
    std::puts("PASS: production stop-only runtime, isolated from SIL");
}
