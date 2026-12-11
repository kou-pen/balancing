// CAD候補を通常StateEstimator経路に接続し、ホストで既存ControlCycleを閉ループ検証する。
#include "sixbar_integration_bench.hpp"
#include "balancing/app/ControlCycle.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <string_view>
using namespace balancing;
using namespace std::chrono_literals;
namespace {
struct Plant {float length;double eq;double a[6][6],b[6][2];float support;};
#include "sixbar_closed_loop_cases.inc"
#include "sixbar_fixed_gain.inc"
using X=std::array<double,6>;
constexpr double pi=3.14159265358979323846,rad=pi/180.;
constexpr double radius=.05, ratio=19.2; // 人工の減速比。実機値の確定ではない。
void check(bool ok,const char* why){if(!ok){std::fprintf(stderr,"FAIL: %s\n",why);std::exit(1);}}
StateEstimatorConfig estimatorConfig(){
    StateEstimatorConfig c{};
    for(unsigned side=0;side<2;++side){
        const float dir=side?-1.f:1.f;
        c.legs[side].motor={{.1f,-.2f},{0,0},{dir,dir},16,24,true};
        // 通常のモデル選択で候補を指定する。旧幾何にはfallbackしない。
        c.legs[side].model=LegGeometryModel::CadSixbarCandidate;
        c.wheels[side]={float(radius),float(ratio),dir,true};
    }
    return c;
}
struct Sensor {
    std::array<C620Motor,2> wheels{C620Motor{{4000,true}},C620Motor{{4000,true}}};
    StateEstimatorInput sample(const Plant& p,const X& x,std::uint64_t us){
        StateEstimatorInput in{};
        in.imu={us,float(x[4]),0,float(x[5]),0,0,true,true};
        in.motors.sampledAtUs=us;
        const double d=std::acos(p.length/.44);
        for(unsigned side=0;side<2;++side){
            const float dir=side?-1.f:1.f;
            for(unsigned i=0;i<2;++i){
                const double q=x[0]+x[4]+(i?-d:d);
                const float motor=(i?-.2f:.1f)+float(1.5*dir*q);
                const float rate=float(1.5*dir*(x[1]+x[5]));
                auto& a=in.motors.rs06[2*side+i];
                a.latest=Rs06FeedbackSample{Rs06StateReport{std::uint8_t(2*side+i+1),0xa6,
                    Rs06Report::Status,Rs06Mode::Running,0,motor,rate,0,30},us};
                a.fresh=true;
            }
            // 位置・RPMを整数のC620報告へ量子化。受信積算・折返しは既存C620Motor。
            const auto counts=std::llround(dir*x[2]*ratio*8192/(2*pi*radius));
            const auto rpm=std::lround(dir*x[3]*ratio*60/(2*pi*radius));
            check(std::abs(rpm)<32768,"rpm range");
            const auto raw=static_cast<std::uint16_t>((counts%8192+8192)%8192);
            wheels[side].onFeedback(C620Feedback{std::uint8_t(side+1),raw,static_cast<std::int16_t>(rpm),0,30},us);
            in.motors.c620[side]=wheels[side].feedback(us);
        }
        return in;
    }
};
bool assist(const ControlSnapshot& s,std::array<float,4>& out) noexcept {
    for(unsigned side=0;side<2;++side){
        const auto& e=s.legs[side].mechanism;
        sixbar_bench::Pose p{e.lengthM,e.thetaBodyRad,e.footXM,e.footYM,
            e.lengthJacobianM[0],e.lengthJacobianM[1],e.thetaJacobian[0],e.thetaJacobian[1]};
        sixbar_bench::SpringAssist a{};
        if(!sixbar_bench::springAssist(p,{true,350,.263f,.1f,.27f},a))return false;
        out[2*side]=a.joint1_nm;out[2*side+1]=a.joint2_nm;
    }
    return true;
}
// 加減速制限済みの速度目標を模擬する。実PS5/RemoteControlServiceは本試験の対象外。
// 0→前進→停止→後退→停止。傾斜・姿勢目標は固定K_300の設計値を維持。
float motionSpeed(unsigned tick,unsigned holdSeconds){
    const float extension=float(holdSeconds)-2.f;
    const float t=tick*.002f;
    if(t<1.f)return 0;
    if(t<2.f)return .25f*(t-1.f);
    if(t<4.f+extension)return .25f;
    if(t<5.f+extension)return .25f*(5.f+extension-t);
    if(t<8.f+extension)return 0;
    if(t<9.f+extension)return -.25f*(t-8.f-extension);
    if(t<11.f+2*extension)return -.25f;
    if(t<12.f+2*extension)return -.25f*(12.f+2*extension-t);
    return 0;
}
void simulate(const Plant& p,unsigned failure,unsigned holdSeconds=0,bool tuned=false){
    const bool fixedMotion=holdSeconds!=0;
    X x{p.eq+3*rad,0,0,0,3*rad,0};
    Sensor sensor; StateEstimator estimator{estimatorConfig()};
    sixbar_bench::Scheduled g{};
    if(fixedMotion)std::copy(std::begin(fixedGain),std::end(fixedGain),g.value);
    else check(sixbar_bench::schedule(p.length,p.length,g),"gain");
    BalanceControlConfig cfg{};
    cfg.lqr.verified=true;cfg.lqr.max_position_error_m=.2f;cfg.lqr.equilibrium_theta_rad=g.value[12];
    for(unsigned i=0;i<2;++i)for(unsigned j=0;j<6;++j)cfg.lqr.gain[i][j]=g.value[i*6+j];
    cfg.legPd={100,10,2,.5f,p.support,true};cfg.yawPi={0,0,0,true};
    cfg.wheelTorqueLimitNm={3,3};cfg.gasCylinder={true,true,assist};
    BalanceControl control{cfg};MotorCommandConfig mc{};
    for(unsigned i=0;i<4;++i)mc.rs06[i]={1.5f,i<2?1.f:-1.f,36.f,true};
    mc.c620={{{.5f,1,6,true},{.5f,-1,6,true}}};
    MotorCommand motor{mc};RobotSequence seq{{50000,true}};
    ControlCycle cycle{estimator,seq,control,motor};
    ControlTickInput in{};
    in.firstElapsed=2000us;
    // 外部確認済みという人工入力はホスト専用。CAN/HALの送信APIなし。
    in.interlocks={true,true,true,true,true,true,MechanismSafety::Safe};
    std::uint64_t us=2000;
    in.observations=sensor.sample(p,x,us);
    in.interlocks.modelVerified=false;in.operations.arm=true;
    auto result=cycle.step(in);
    check(result.sequence.state==RobotState::Disarmed&&!result.motorCommandPreview,"unverified block");
    in.operations.arm=false;in.interlocks.modelVerified=true;
    us+=2000;in.observations=sensor.sample(p,x,us);cycle.step(in);
    in.operations.arm=true;us+=2000;in.observations=sensor.sample(p,x,us);
    result=cycle.step(in);
    check(result.sequence.state==RobotState::Arming&&!result.motorCommandPreview,"arming");
    in.operations.arm=false;in.armFeedback.session=result.sequence.armSession;
    in.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    us+=2000;in.observations=sensor.sample(p,x,us);
    result=cycle.step(in);
    check(result.sequence.state==RobotState::Balancing&&!result.motorCommandPreview,"transition");
    std::deque<double> wheel(2,0.),hip(3,0.);
    double held=0.,peak=0.,position_error=0.,velocity_error=0.;
    unsigned sat=0;
    double forwardMean=0.,reverseMean=0.,maxRefError=0.,stopPosition=0.,forwardStart=0.,reverseStart=0.,firstStop=0.,reverseEnd=0.;
    const unsigned extension=fixedMotion?(holdSeconds-2)*500:0;
    const unsigned ticks=fixedMotion?8000+2*extension:3000;
    for(unsigned tick=0;tick<ticks;++tick){
        if(fixedMotion){OperatorTarget target{};target.speed_m_s=motionSpeed(tick,holdSeconds);in.movingTarget=target;}
        us+=2000;in.observations=sensor.sample(p,x,us);result=cycle.step(in);
        check(result.sequence.state==RobotState::Balancing&&result.estimate&&result.motorCommandPreview,"cycle");
        const auto& s=*result.estimate;const auto& v=*result.motorCommandPreview;
        check(s.fixtureOnly&&v.fixtureOnly&&s.elapsed==2000us,"fixture boundary");
        if(fixedMotion){
            check(result.appliedReference.has_value(),"moving reference");
            const auto& ref=*result.appliedReference;
            check(ref.forwardVelocityMps==motionSpeed(tick,holdSeconds),"speed reference");
            maxRefError=std::max(maxRefError,std::abs(double(ref.positionM)-s.chassis.positionM));
            if(tick==500)forwardStart=x[2];
            if(tick>=1750+extension&&tick<2000+extension)forwardMean+=x[3]/250.;
            if(tick==2500+extension)firstStop=x[2];
            if(tick==4000+extension)reverseStart=x[2];
            if(tick>=5250+2*extension&&tick<5500+2*extension)reverseMean+=x[3]/250.;
            if(tick==6000+2*extension)reverseEnd=x[2];
            if(tick==ticks-500)stopPosition=x[2];
        }
        check(std::abs(s.legs[0].thetaVerticalRad-x[0])<2e-6&&std::abs(s.legs[0].thetaVerticalRateRadS-x[1])<2e-6,"coordinate");
        position_error=std::max(position_error,std::abs(s.chassis.positionM-x[2]));
        velocity_error=std::max(velocity_error,std::abs(s.chassis.velocityMps-x[3]));
        double tw=0.,tp=0.;
        for(unsigned i=0;i<2;++i)tw+=v.c620[i].limitedCurrentA*mc.c620[i].currentDirection*mc.c620[i].wheelTorqueNmPerAmp;
        for(unsigned i=0;i<4;++i)tp+=v.rs06[i].limitedMotorTorqueNm*mc.rs06[i].motorDirection*mc.rs06[i].motorRevsPerJointRev;
        sat+=v.status==CommandStatus::Saturated;
        check(std::abs(tp)<12,"hip candidate limit");
        if(tick%2==0)held=tp;
        wheel.push_back(tw);hip.push_back(held);
        const double u[2]={wheel.front(),hip.front()};wheel.pop_front();hip.pop_front();
        X nx{};
        for(unsigned i=0;i<6;++i){
            for(unsigned j=0;j<6;++j)nx[i]+=p.a[i][j]*(x[j]-(j==0?p.eq:0.));
            for(unsigned j=0;j<2;++j)nx[i]+=p.b[i][j]*u[j];
        }
        nx[0]+=p.eq;x=nx;
        peak=std::max({peak,std::abs(x[0]-p.eq)/rad,std::abs(x[4])/rad});
        check(std::isfinite(peak)&&peak<30,"linear domain");
    }
    if(fixedMotion){
        const bool tracking=std::abs(forwardMean-.25)<.025&&std::abs(reverseMean+.25)<.025;
        std::printf("MOTION %.0fmm hold=%us tracking=%s forward %.6f reverse %.6f final_v %.6f peak %.5f deg pos %.6f forward_distance %.6f reverse_distance %.6f release_drift %.6f last1s_drift %.6f ref_error %.6f sat %u final_angles %.6f/%.6f deg\n",p.length*1000,holdSeconds,tracking?"PASS":"FAIL",forwardMean,reverseMean,x[3],peak,x[2],firstStop-forwardStart,reverseEnd-reverseStart,reverseStart-firstStop,x[2]-stopPosition,maxRefError,sat,(x[0]-p.eq)/rad,x[4]/rad);
        // 2秒の応答は性能評価結果を報告し、FAILを隠さない。5秒保持の定常追従は回帰条件。
        if(holdSeconds==5||tuned)check(tracking,"velocity tracking");
        if(tuned)check(std::abs(reverseStart-firstStop)<.06,"tuned release drift");
        check(std::abs(x[3])<.01&&std::abs(x[2]-stopPosition)<.01,"stopped");
        check(firstStop-forwardStart>.4&&reverseEnd-reverseStart<-.4,"travel direction");
        check(std::abs(reverseStart-firstStop)<.1&&maxRefError<=.200001,"stop and bounded reference");
    }else check(std::abs(x[0]-p.eq)/rad<.02&&std::abs(x[4])/rad<.02,"terminal");
    check(position_error<2e-6&&velocity_error<.0002,"quantization");
    check(sat==0,"artificial limit");
    // 各脚長で異なる故障を注入。復旧しても自動ARMしない。
    // 制御停止だけを分離するため、6ms空白中も車輪CAN報告は継続させる。
    if(failure==2){sensor.sample(p,x,us+2000);sensor.sample(p,x,us+4000);}
    us+=failure==2?6000:2000;in.observations=sensor.sample(p,x,us);
    if(failure==0)in.observations.motors.rs06[3].fresh=false;
    if(failure==1)in.observations.motors.rs06[0].latest->report.angleRad=-2.f;
    result=cycle.step(in);
    check(result.sequence.state==RobotState::Fault&&result.sequence.desiredMotorState==DesiredMotorState::StopAll&&!result.motorCommandPreview&&!result.mathematicalTorques,"fault stop");
    check(seq.currentFault().has_value(),"fault latched");
    const auto cause=seq.currentFault()->primaryCause;
    check(cause==(failure==2?FaultFlags::ControlTiming:FaultFlags::InterlockLost),"fault cause");
    us+=2000;in.observations=sensor.sample(p,x,us);
    check(cycle.step(in).sequence.state==RobotState::Fault,"no auto recovery");
    std::printf("PASS control/fault invariants %.0fmm: peak %.5f deg final %.6f / %.6f deg poserr %.3g m velerr %.3g m/s sat %u fault %u\n",
                p.length*1000,peak,(x[0]-p.eq)/rad,x[4]/rad,position_error,velocity_error,sat,unsigned(cause));
}
}
int main(int argc,char** argv){
    const bool tuned=argc==2&&std::string_view(argv[1])=="--tuned-motion";
    const bool motion=tuned||(argc==2&&std::string_view(argv[1])=="--fixed-motion");
    for(unsigned i=0;i<3;++i){if(motion){simulate(cases[i],i,2,tuned);simulate(cases[i],i,5,tuned);}else simulate(cases[i],i);}
}
