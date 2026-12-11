// ホスト限定の閉ループSIL。製品のverifiedやARMを変更しない。
// IMUと車輪状態は理想観測、脚は候補解析式。StateEstimator本体の代替ではない。
#include "sixbar_integration_bench.hpp"
#include "balancing/control/controller/BalanceControl.hpp"
#include "balancing/control/controller/MotorCommand.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <limits>
using namespace balancing;
using namespace std::chrono_literals;
namespace {
struct Plant {float length;double eq;double a[6][6],b[6][2];float support;};
#include "sixbar_closed_loop_cases.inc"
using X=std::array<double,6>;
constexpr double rad=3.14159265358979323846/180.;
void check(bool ok,const char* why){if(!ok){std::fprintf(stderr,"FAIL: %s\n",why);std::exit(1);}}
LegMotorTransform mapping(unsigned side){
    // 左右の符号が逆でも同じ機構角に戻る人工校正。実物の符号ではない。
    const float dir=side? -1.f:1.f;
    return {{.1f,-.2f},{0,0},{dir,dir},16,24,true};
}
bool snapshot(const Plant& p,const X& x,bool lut,ControlSnapshot& s){
    s={};s.fixtureOnly=true;s.elapsed=2000us;
    s.body.pitchRad=float(x[4]);s.body.pitchRateRadS=float(x[5]);
    s.chassis={float(x[2]),float(x[3])};
    const float d=std::acos(p.length/.44f);
    // StateEstimatorの契約: θ_vertical = θ_body - Pitch。
    const float theta=float(x[0]+x[4]),rate=float(x[1]+x[5]);
    for(unsigned side=0;side<2;++side){
        const auto m=mapping(side);
        const std::array<float,2> q{theta+d,theta-d};
        std::array<float,2> a{},v{};
        for(unsigned i=0;i<2;++i){
            a[i]=m.motorZeroRad[i]+q[i]*1.5f*m.direction[i];
            v[i]=rate*1.5f*m.direction[i];
        }
        LegJointState j{};
        if(!LegKinematics::motorToJoint(m,a,v,j))return false;
        sixbar_bench::Pose pose{};
        if(!(lut?sixbar_bench::lookup:sixbar_bench::standard)(j.angleRad[0],j.angleRad[1],true,pose))return false;
        LegEstimate e{};
        e.lengthM=pose.length_m;e.thetaBodyRad=pose.theta_rad;
        e.lengthJacobianM={pose.dlength_dq1,pose.dlength_dq2};
        e.thetaJacobian={pose.dtheta_dq1,pose.dtheta_dq2};
        e.footXM=pose.foot_x_m;e.footYM=pose.foot_y_m;
        for(unsigned i=0;i<2;++i){
            e.lengthRateMps+=e.lengthJacobianM[i]*j.velocityRadS[i];
            e.thetaRateRadS+=e.thetaJacobian[i]*j.velocityRadS[i];
        }
        s.legs[side]={e,e.thetaBodyRad-s.body.pitchRad,e.thetaRateRadS-s.body.pitchRateRadS};
    }
    return true;
}
bool assist(const ControlSnapshot& s,std::array<float,4>& out) noexcept {
    for(unsigned side=0;side<2;++side){
        const auto& e=s.legs[side].mechanism;
        sixbar_bench::Pose p{e.lengthM,e.thetaBodyRad,e.footXM,e.footYM,
                            e.lengthJacobianM[0],e.lengthJacobianM[1],e.thetaJacobian[0],e.thetaJacobian[1]};
        sixbar_bench::SpringAssist a{};
        if(!sixbar_bench::springAssist(p,{true,350.f,.263f,.1f,.27f},a))return false;
        out[2*side]=a.joint1_nm;out[2*side+1]=a.joint2_nm;
    }
    return true;
}
void simulate(const Plant& p,bool lut,bool gas){
    // 固定長でゲインを1回選び、既存BalanceControlをそのまま保持する。
    // 可変脚長中のゲイン更新やPD動力学は本試験に含まない。
    X x{p.eq+3*rad,0,0,0,3*rad,0};
    ControlSnapshot s{};
    check(snapshot(p,x,lut,s),"initial observation");
    sixbar_bench::Scheduled g{};
    check(sixbar_bench::schedule(s.legs[0].mechanism.lengthM,s.legs[1].mechanism.lengthM,g),"gain");
    BalanceControlConfig cfg{};
    // verified=trueはこのホスト数学試験の内部だけ。実機設定生成は行わない。
    cfg.lqr.verified=true;cfg.lqr.max_position_error_m=.2f;
    cfg.lqr.equilibrium_theta_rad=g.value[12];
    for(unsigned i=0;i<2;++i)for(unsigned j=0;j<6;++j)cfg.lqr.gain[i][j]=g.value[i*6+j];
    cfg.legPd={100,10,2,.5f,p.support,true};cfg.yawPi={0,0,0,true};
    cfg.wheelTorqueLimitNm={3,3};cfg.gasCylinder={gas,gas,assist};
    BalanceControl control{cfg};check(control.initialize(s),"init controller");
    MotorCommandConfig mc{};
    // 人工換算・上限。軸別飽和が出た場合もプラントに制限後の値を渡す。
    for(unsigned i=0;i<4;++i)mc.rs06[i]={1.5f,i<2?1.f:-1.f,36.f,true};
    mc.c620={{{.5f,1,6,true},{.5f,-1,6,true}}};
    MotorCommand motor{mc};
    std::deque<double> wheel(2,0.),hip(3,0.);
    double held=0.,peak=0.,maxdiff=0.;unsigned sat=0;
    for(unsigned tick=0;tick<3000;++tick){
        check(snapshot(p,x,lut,s),"sample");
        check(std::abs(s.legs[0].thetaVerticalRad-x[0])<2e-6,"vertical sign");
        check(std::abs(s.legs[0].thetaVerticalRateRadS-x[1])<2e-6,"rate sign");
        const auto result=control.compute(s,{});
        check(result&&result->fixtureOnly,"controller");
        const auto preview=motor.evaluate(*result);
        check(preview.fixtureOnly&&(preview.status==CommandStatus::Ready||preview.status==CommandStatus::Saturated),"preview");
        sat+=preview.status==CommandStatus::Saturated;
        double tw=0.,tp=0.;
        for(unsigned i=0;i<2;++i)tw+=preview.c620[i].limitedCurrentA*mc.c620[i].currentDirection*mc.c620[i].wheelTorqueNmPerAmp;
        // Jθ=[.5,.5]なので4軸の機構トルク和が両脚合計仮想角トルク。
        // 軸力・ばねは逆符号対で和0。固定長プラントは伸縮方向を拘束する。
        for(unsigned i=0;i<4;++i)tp+=preview.rs06[i].limitedMotorTorqueNm*mc.rs06[i].motorDirection*mc.rs06[i].motorRevsPerJointRev;
        double want[2]{};
        for(unsigned i=0;i<2;++i)for(unsigned j=0;j<6;++j){
            const double error=j==0?x[j]-g.value[12]:j==2?std::clamp(x[j],-.2,.2):x[j];
            want[i]-=g.value[6*i+j]*error;
        }
        if(preview.status==CommandStatus::Ready){
            maxdiff=std::max({maxdiff,std::abs(tw-want[0]),std::abs(tp-want[1])});
        }
        check(std::abs(tp)<12.,"candidate hip bound (no added clip)");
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
        check(std::isfinite(peak)&&peak<30,"linear region");
    }
    check(maxdiff<1e-4,"control parity");
    check(std::abs(x[0]-p.eq)/rad<.01&&std::abs(x[4])/rad<.01,"terminal angles");
    check(sat==0,"nominal artificial axis saturation");
    std::printf("PASS L=%.0fmm LUT=%d gas=%d peak=%.4fdeg final=%.6f/%.6fdeg torque_delta=%.3g sat=%u\n",
                p.length*1000,lut,gas,peak,(x[0]-p.eq)/rad,x[4]/rad,maxdiff,sat);
    // 破損した観測に対する候補境界は拒否。製品StateEstimatorの鮮度検査は既存テスト対象。
    x[0]=std::numeric_limits<double>::quiet_NaN();
    check(!snapshot(p,x,lut,s),"invalid observation");
    control.reset();
    check(!control.compute(s,{}),"reset blocks output");
}
}
int main(){for(const auto& p:cases)for(bool lut:{false,true})for(bool gas:{false,true})simulate(p,lut,gas);}
