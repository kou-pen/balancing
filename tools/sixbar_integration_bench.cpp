#include "sixbar_integration_bench.hpp"
#include <cmath>
#include <algorithm>
#include <limits>

namespace sixbar_bench {
namespace {
// Webの既定候補をビルド時に再計算した検証専用テーブル。
// 実機ゲイン認定フラグも製品設定への書込APIも持たない。
#include "sixbar_schedule_table.inc"
}

bool schedule(float left_m,float right_m,Scheduled& out) noexcept {
    out={};
    if(!std::isfinite(left_m)||!std::isfinite(right_m)||left_m<=0||right_m<=0) return false;
    // 平均を先に計算。目標脚長は使わない。外挿はしない。
    const float length=500.f*left_m+500.f*right_m;
    if(!std::isfinite(length)) return false;
    out.clamped=length<min_mm||length>max_mm;
    const float p=(std::clamp(length,min_mm,max_mm)-min_mm)*inv_step_mm;
    const unsigned index=std::min(static_cast<unsigned>(p),intervals-1);
    const float fraction=p-static_cast<float>(index);
    for(unsigned j=0;j<13;++j)
        out.value[j]=base[index][j]+fraction*delta[index][j];
    return true;
}

bool springAssist(const Pose& p,const Spring& s,SpringAssist& out) noexcept {
    out={};
    if(!s.installed) return true;
    if(!std::isfinite(s.force_n)||!std::isfinite(s.max_length_m)||
       !std::isfinite(s.stroke_m)||!std::isfinite(s.progression)||
       s.force_n<0||s.max_length_m<=0||s.stroke_m<=0||s.progression<0||
       !std::isfinite(p.length_m)||!std::isfinite(p.dlength_dq1)||
       !std::isfinite(p.dlength_dq2)||p.length_m<.199999f||p.length_m>.400001f||
       p.dlength_dq1>=0||p.dlength_dq2!=-p.dlength_dq1) return false;
    // 同じ周期のL/Jからsinδ,cosδを再利用。倍角式により追加の三角関数なし。
    const float sd=-p.dlength_dq1*(1.f/.22f),cd=p.length_m*(1.f/.44f);
    if(std::fabs(sd*sd+cd*cd-1.f)>2e-5f) return false;
    const float sin2=2.f*sd*cd,cos2=cd*cd-sd*sd;
    constexpr float x=.220f-.0095506f,y=.0541644f;
    const float vx=x+.052f*cos2,vy=y-.052f*sin2;
    const float ell=std::sqrt(vx*vx+vy*vy);
    const float compression=(s.max_length_m-ell)/s.stroke_m;
    if(!std::isfinite(compression)||compression<0||compression>1) return false;
    const float force=s.force_n*(1.f+s.progression*compression);
    const float support=force*(.104f*(x*sin2+y*cos2))/(ell*.44f*sd);
    const float t1=support*p.dlength_dq1,t2=support*p.dlength_dq2;
    if(!std::isfinite(force)||!std::isfinite(support)||!std::isfinite(t1)||!std::isfinite(t2)) return false;
    out={ell,force,support,t1,t2};
    return true;
}

#if defined(__arm__) || defined(__thumb__)
bool measureCycles(bool lut,bool foot,CycleStats& out) noexcept {
    out={};
    // DWTを勝手に起動・リセットしない。既存時計と共有しても時刻を壊さない。
    auto& ctrl=*reinterpret_cast<volatile const std::uint32_t*>(0xE0001000u);
    auto& cnt=*reinterpret_cast<volatile const std::uint32_t*>(0xE0001004u);
    if(!(ctrl&1u)) return false;
    volatile float sink=0.f;
    const auto solver=lut?lookup:standard;
    std::uint32_t min=std::numeric_limits<std::uint32_t>::max(),max=0,total=0;
    for(unsigned i=0;i<128;++i){
        const float d=.45f+.64f*(static_cast<float>(i)*(1.f/127.f));
        const float t=-.7f+1.4f*(static_cast<float>(i)*(1.f/127.f));
        Pose p{};
        const std::uint32_t start=cnt;
        if(!solver(t+d,t-d,foot,p)) return false;
        sink=p.length_m+p.theta_rad+p.dlength_dq1+p.foot_x_m+p.foot_y_m;
        const std::uint32_t elapsed=cnt-start;
        if(elapsed==0||elapsed>std::numeric_limits<std::uint32_t>::max()-total) return false;
        min=std::min(min,elapsed);max=std::max(max,elapsed);total+=elapsed;
    }
    (void)sink;
    out={min,max,total,128u};
    return true;
}
#endif
}
