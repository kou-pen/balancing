// CAD候補を通常StateEstimator経路に接続し、ホストで既存ControlCycleを閉ループ検証する。
#include "sixbar_integration_bench.hpp"
#include "nonlinear_sil_plant.hpp"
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
#include "sixbar_nonlinear_cases.inc"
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
    StateEstimatorInput sample(const Plant& p,const X& x,std::uint64_t us){return sample(x,us,p.length,0);}
    StateEstimatorInput sample(const X& x,std::uint64_t us,double length,double lengthRate){
        StateEstimatorInput in{};
        in.imu={us,float(x[4]),0,float(x[5]),0,0,true,true};
        in.motors.sampledAtUs=us;
        const double d=std::acos(length/.44),dRate=-lengthRate/(.44*std::sin(d));
        for(unsigned side=0;side<2;++side){
            const float dir=side?-1.f:1.f;
            for(unsigned i=0;i<2;++i){
                const double q=x[0]+x[4]+(i?-d:d);
                const float motor=(i?-.2f:.1f)+float(1.5*dir*q);
                const float rate=float(1.5*dir*(x[1]+x[5]+(i?-dRate:dRate)));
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

void simulateNonlinear(const nonlinear_sil::Model& p,bool gas,float motorLimit){
    using nonlinear_sil::State;
    const bool low=motorLimit<4;
    State x{p.eq+3*rad,0,0,0,3*rad,0,p.length,0};
    // 独立の位置エネルギー差分から得た軸力を用いて、静止平衡点を検査。
    const auto eq=nonlinear_sil::derivative(p,{p.eq,0,0,0,0,0,p.length,0},0,0,2*p.supportEach,0);
    for(double a:eq)check(std::abs(a)<1e-6,"nonlinear equilibrium");
    // 形状の初期値はPython CAD候補と一致しなければならない。
    const auto pos=nonlinear_sil::offsets(p.length/.44,std::sqrt(1-std::pow(p.length/.44,2)));
    for(unsigned i=0;i<pos.size();++i)
        check(std::abs(pos[i][0]-p.masses[i].x)<1e-10&&std::abs(pos[i][1]-p.masses[i].y)<1e-10,"CAD positions");
    Sensor sensor;StateEstimator estimator{estimatorConfig()};
    BalanceControlConfig cfg{};
    cfg.lqr.verified=true;cfg.lqr.max_position_error_m=.2f;cfg.lqr.equilibrium_theta_rad=fixedGain[12];
    for(unsigned i=0;i<2;++i)for(unsigned j=0;j<6;++j)cfg.lqr.gain[i][j]=fixedGain[i*6+j];
    // P0: ARM時の脚長を固定目標。支持力とPDは数学比較値で、実機設定ではない。
    cfg.legPd={800,40,0,0,float(nonlinearCases[1].supportEach),true};
    cfg.yawPi={0,0,0,true};cfg.wheelTorqueLimitNm={3,3};cfg.gasCylinder={gas,gas,assist};
    BalanceControl control{cfg};MotorCommandConfig mc{};
    for(unsigned i=0;i<4;++i)mc.rs06[i]={1.5f,i<2?1.f:-1.f,motorLimit,true};
    mc.c620={{{.5f,1,6,true},{.5f,-1,6,true}}};
    MotorCommand motor{mc};RobotSequence seq{{50000,true}};ControlCycle cycle{estimator,seq,control,motor};
    ControlTickInput in{};in.firstElapsed=2000us;
    in.interlocks={true,true,true,true,true,true,MechanismSafety::Safe};
    std::uint64_t us=0;
    auto sample=[&](){
        us+=2000;X z{};std::copy_n(x.begin(),6,z.begin());
        in.observations=sensor.sample(z,us,x[6],x[7]);
    };
    // 実機のARM許可ではない。既存ControlCycleを人工観測・人工interlockで通す。
    sample();in.interlocks.modelVerified=false;in.operations.arm=true;
    auto result=cycle.step(in);check(result.sequence.state==RobotState::Disarmed&&!result.motorCommandPreview,"unverified block");
    in.operations.arm=false;in.interlocks.modelVerified=true;sample();cycle.step(in);
    in.operations.arm=true;sample();result=cycle.step(in);
    check(result.sequence.state==RobotState::Arming&&!result.motorCommandPreview,"arming");
    in.operations.arm=false;in.armFeedback.session=result.sequence.armSession;in.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    sample();result=cycle.step(in);check(result.sequence.state==RobotState::Balancing&&!result.motorCommandPreview,"transition");
    std::deque<double> wheels(2,0.);std::deque<std::array<double,2>> legs(3,{0.,0.});
    std::array<double,2> held{};
    double peak=0,maxLegError=0,maxMotor=0,forward=0,reverse=0,maxEstError=0,finalDrift=0,maxSymError=0;
    unsigned tick=0,saturated=0;bool plantStopped=false,domainStopped=false;
    for(;tick<8000;++tick){
        OperatorTarget target{};target.speed_m_s=motionSpeed(tick,2);in.movingTarget=target;
        sample();result=cycle.step(in);
        check(result.sequence.state==RobotState::Balancing&&result.estimate&&result.motorCommandPreview,"nonlinear cycle");
        const auto& s=*result.estimate;const auto& v=*result.motorCommandPreview;
        check(s.fixtureOnly&&v.fixtureOnly&&s.elapsed==2000us,"fixture boundary");
        check(v.status==CommandStatus::Ready||v.status==CommandStatus::Saturated,"preview");
        maxEstError=std::max(maxEstError,std::abs(double(s.legs[0].mechanism.lengthM)-x[6]));
        check(std::abs(s.legs[0].mechanism.lengthRateMps-x[7])<2e-5,"length rate estimate");
        check(std::abs(s.legs[0].thetaVerticalRad-x[0])<2e-6,"angle estimate");
        saturated+=v.status==CommandStatus::Saturated;
        // 制限後の6軸だけをプラントに戻す。電気的符号を機構座標へ戻し、
        // 左右対称条件の成立を検査してから片脚2軸に畳む。
        double tw=0;std::array<double,4> joint{};
        for(unsigned i=0;i<2;++i)tw+=v.c620[i].limitedCurrentA*mc.c620[i].currentDirection*mc.c620[i].wheelTorqueNmPerAmp;
        for(unsigned i=0;i<4;++i){
            maxMotor=std::max(maxMotor,std::abs(double(v.rs06[i].limitedMotorTorqueNm)));
            joint[i]=v.rs06[i].limitedMotorTorqueNm*mc.rs06[i].motorDirection*mc.rs06[i].motorRevsPerJointRev;
        }
        check(maxMotor<=motorLimit+1e-6,"motor cap");
        const double symError=std::max(std::abs(joint[0]-joint[2]),std::abs(joint[1]-joint[3]));
        maxSymError=std::max(maxSymError,symError);
        if(symError>=1e-4)std::fprintf(stderr,"sym diff %.9g at %u\n",symError,tick);
        check(symError<1e-4,"symmetric axes");
        // 左右のfloat32丸めの差は数学対称モデルへ平均して渡す。
        if(tick%2==0)held={(joint[0]+joint[2])/2,(joint[1]+joint[3])/2};
        wheels.push_back(tw);legs.push_back(held);
        const auto u=legs.front();const double wheel=wheels.front();legs.pop_front();wheels.pop_front();
        if(tick<3)check(u[0]==0&&u[1]==0,"leg startup delay");
        if(tick<2)check(wheel==0,"wheel startup delay");
        // 押し外乱は停止中の200ms。支持力だけでなく姿勢復帰も同時評価する。
        try{x=nonlinear_sil::step(p,x,wheel,u[0],u[1],gas,tick>=3000&&tick<3100?15:0);}
        catch(const std::out_of_range&){plantStopped=true;domainStopped=true;break;}
        maxLegError=std::max(maxLegError,std::abs(x[6]-p.length));
        peak=std::max({peak,std::abs(x[0]-p.eq)/rad,std::abs(x[4])/rad});
        if(peak>=30){plantStopped=true;break;}
        if(tick>=1750&&tick<2000)forward+=x[3]/250.;
        if(tick>=5250&&tick<5500)reverse+=x[3]/250.;
        if(tick==7500)finalDrift=x[2];
    }
    // 数学域の外は衝突や機械ストッパを作らず停止。実機故障認定ではない。
    if(low){check(domainStopped&&saturated>0&&tick>0,"insufficient torque must leave mathematical domain");}
    else{
        check(!plantStopped&&tick==8000,"nonlinear complete");
        check(maxLegError<.01&&std::abs(x[6]-p.length)<.001,"fixed length tracking");
        check(saturated==0,"nominal candidate saturation");
        check(std::abs(forward-.25)<.025&&std::abs(reverse+.25)<.025,"velocity tracking");
        check(std::abs(x[3])<.01&&std::abs(x[2]-finalDrift)<.01,"terminal stop");
    }
    check(maxEstError<2e-6,"length estimate");
    // 通常のセンサ欠測経路で停止することを独立確認。数学域外を実機の
    // 安全判定へ流用せず、最後の有効状態で人工欠測を注入する。
    if(!plantStopped){
        sample();in.observations.motors.rs06[3].fresh=false;result=cycle.step(in);
        check(result.sequence.state==RobotState::Fault&&result.sequence.desiredMotorState==DesiredMotorState::StopAll&&!result.motorCommandPreview,"fault stop");
        sample();check(cycle.step(in).sequence.state==RobotState::Fault,"no auto recovery");
    }
    std::printf("NONLINEAR L=%.0f gas=%d cap=%.1f ticks=%u domain_stop=%d sat=%u peak_deg=%.4f max_leg_err_mm=%.4f final_L_mm=%.4f motor_peak=%.4f forward=%.6f reverse=%.6f final_v=%.6f max_sym_diff=%.9g\n",
        p.length*1000,gas,motorLimit,tick,plantStopped,saturated,peak,maxLegError*1000,x[6]*1000,maxMotor,forward,reverse,x[3],maxSymError);
}
}
int main(int argc,char** argv){
    if(argc==2&&std::string_view(argv[1])=="--nonlinear-probe"){
        for(double L:{.21,.30,.39})for(double Ld:{-.08,0.,.08})for(double axial:{-100.,100.,200.}){
            const auto a=nonlinear_sil::derivative(nonlinearCases[1],{.04,.15,.03,.1,-.02,.2,L,Ld},1.2,-.7,axial,7);
            std::printf("%.17g %.17g %.17g",L,Ld,axial);
            for(double v:a)std::printf(" %.17g",v);
            std::puts("");
        }
        return 0;
    }
    if(argc==2&&std::string_view(argv[1])=="--nonlinear"){
        for(const auto& p:nonlinearCases)for(bool gas:{false,true})simulateNonlinear(p,gas,12);
        for(bool gas:{false,true})simulateNonlinear(nonlinearCases[1],gas,3);
        return 0;
    }
    const bool tuned=argc==2&&std::string_view(argv[1])=="--tuned-motion";
    const bool motion=tuned||(argc==2&&std::string_view(argv[1])=="--fixed-motion");
    for(unsigned i=0;i<3;++i){if(motion){simulate(cases[i],i,2,tuned);simulate(cases[i],i,5,tuned);}else simulate(cases[i],i);}
}