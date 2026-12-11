// Web既定候補のC++転記を検証する。製品の設定・物理認定とは分離。
#include "sixbar_integration_bench.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
using namespace sixbar_bench;
namespace {
#include "sixbar_integration_refs.inc"
void check(bool b,const char* why){if(!b){std::fprintf(stderr,"FAIL: %s\n",why);std::exit(1);}}
}
int main(){
    double maxgain=0.,maxeq=0.,maxsupport=0.;
    const Spring spring{true,350.f,.263f,.100f,.27f};
    for(const auto& ref:refs){
        const float length=ref[0]*.001f;
        Scheduled g{};
        // 左右差があっても平均実脚長で選ぶ。
        check(schedule(length-.01f,length+.01f,g),"schedule");
        for(unsigned j=0;j<12;++j)maxgain=std::max(maxgain,std::abs(double(g.value[j])-ref[j+1]));
        maxeq=std::max(maxeq,std::abs(double(g.value[12])-ref[13]));
        // 端点の角度丸めは、比較用に候補域内へ1umずらす。
        const float d=std::acos(std::clamp(length,.200001f,.399999f)/.44f);
        Pose pose{};
        check(lookup(d,-d,false,pose),"pose");
        SpringAssist a{};
        check(springAssist(pose,spring,a),"spring");
        check(std::abs(a.length_m-ref[14])<2e-6f,"spring length");
        check(std::abs(a.force_n-ref[15])<.01f,"spring force");
        maxsupport=std::max(maxsupport,std::abs(double(a.support_n)-ref[16]));
        check(std::abs(a.joint1_nm+a.joint2_nm)<1e-5f,"common rotation work");
        check(std::abs(a.joint1_nm-a.support_n*pose.dlength_dq1)<1e-5f,"joint virtual work");
        SpringAssist off{1,2,3,4,5};
        check(springAssist(pose,Spring{},off)&&off.support_n==0&&off.joint1_nm==0,"not installed");
        check(!springAssist(pose,Spring{true,350.f,.1f,.01f,0.f},off)&&off.force_n==0,"stroke rejection");
    }
    Scheduled lo{},hi{},a{},b{};
    check(schedule(.1f,.1f,lo)&&lo.clamped&&schedule(.2f,.2f,a),"lower clamp");
    check(schedule(.5f,.5f,hi)&&hi.clamped&&schedule(.4f,.4f,b),"upper clamp");
    for(unsigned j=0;j<13;++j)check(std::abs(lo.value[j]-a.value[j])<1e-4f&&std::abs(hi.value[j]-b.value[j])<1e-4f,"clamp value");
    check(!schedule(std::numeric_limits<float>::quiet_NaN(),.3f,a)&&a.value[0]==0,"invalid length");
    check(!schedule(0.f,.3f,a),"zero length");
    check(maxgain<1e-3&&maxeq<1e-6&&maxsupport<.01,"numerical parity");
    std::printf("PASS %zu poses; K max abs %.9g, eq rad %.9g, spring support N %.9g\n",sizeof(refs)/sizeof(refs[0]),maxgain,maxeq,maxsupport);
}
