#include "sixbar_bench.hpp"
#include <cmath>
#include <cstdint>
namespace sixbar_bench {
namespace {
constexpr float pi=3.14159265358979323846f;
constexpr float inv_step=572.9577951308232f;
constexpr float min_delta=0.4296996661514246f; // acos(400/440)
constexpr float max_delta=1.0989344895152547f; // acos(200/440)
// ビルド時生成の901点。静的初期化のみ。RAMへのコピーを必要としない。
constexpr float table[901]={
#include "sixbar_sin_table.inc"
};
float sample(float p) noexcept {
    // 上端では最後の区間を選ぶ。丸めで901番目を読まない。
    const auto i=static_cast<unsigned>(p);
    const unsigned j=i<900u?i:899u;
    return table[j]+(p-static_cast<float>(j))*(table[j+1]-table[j]);
}
void std_pair(float a,float& s,float& c) noexcept {
    s=std::sin(a); c=std::cos(a);
}
void lut_pair(float a,float& s,float& c) noexcept {
    // [-π,π] 内で同一インデックス変換を使い、cosも同じ表の補角から取る。
    float p=std::fabs(a)*inv_step;
    if(p>1800.f) p=1800.f; // πのfloat丸めのみを吸収
    const bool second=p>900.f;
    if(second) p=1800.f-p;
    s=sample(p);
    c=sample(900.f-p);
    if(a<0.f) s=-s;
    if(second) c=-c;
}
template<bool lut>
bool solve(float q1,float q2,bool foot,Pose& out) noexcept {
    out={};
    if(!std::isfinite(q1)||!std::isfinite(q2)||std::fabs(q1)>pi||std::fabs(q2)>pi)
        return false;
    const float delta=.5f*(q1-q2);
    // 近似後のLではなく分岐角で評価。機械安全域を認定するものではない。
    if(delta<min_delta||delta>max_delta) return false;
    const float theta=.5f*(q1+q2);
    float s,c;
    if constexpr(lut) lut_pair(delta,s,c); else std_pair(delta,s,c);
    out.length_m=.44f*c;
    out.theta_rad=theta;
    out.dlength_dq1=-.22f*s;
    out.dlength_dq2=-out.dlength_dq1;
    out.dtheta_dq1=.5f;
    out.dtheta_dq2=.5f;
    if(foot){
        if constexpr(lut) lut_pair(theta,s,c); else std_pair(theta,s,c);
        out.foot_x_m=out.length_m*s;
        out.foot_y_m=-out.length_m*c;
    }
    return true;
}
}
bool standard(float q1,float q2,bool foot,Pose& out) noexcept {
    return solve<false>(q1,q2,foot,out);
}
bool lookup(float q1,float q2,bool foot,Pose& out) noexcept {
    return solve<true>(q1,q2,foot,out);
}
bool sincos_lookup(float a,float& s,float& c) noexcept {
    s=c=0.f;
    if(!std::isfinite(a)||std::fabs(a)>pi) return false;
    lut_pair(a,s,c); return true;
}
}
