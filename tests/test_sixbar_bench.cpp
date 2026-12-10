// オフライン数値照合とホスト時間参考測定。ARM実測ではない。
#include "sixbar_bench.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <vector>
namespace {
constexpr double pi=3.14159265358979323846;
void require(bool ok,const char* why){if(!ok){std::fprintf(stderr,"FAIL: %s\n",why);std::exit(1);}}
using sixbar_bench::Pose;
using Solver=bool(*)(float,float,bool,Pose&) noexcept;
struct Input{float q1,q2;};
void bench(const char* name,Solver solver,const std::vector<Input>& inputs,bool foot){
    // 全出力を加算して最適化による計算削除を防止。ホストの相対参考値のみ。
    volatile float sink=0;
    const auto start=std::chrono::steady_clock::now();
    for(int repeat=0;repeat<50;++repeat) for(auto q:inputs){
        Pose p{};
        if(!solver(q.q1,q.q2,foot,p)) std::abort();
        sink+=p.length_m+p.theta_rad+p.dlength_dq1+p.foot_x_m+p.foot_y_m;
    }
    const auto ns=std::chrono::duration<double,std::nano>(std::chrono::steady_clock::now()-start).count();
    std::printf("%s foot=%d: %.2f ns/pose (host only; checksum %.4g)\n",name,foot,ns/(50*inputs.size()),static_cast<double>(sink));
}
}
int main(){
    double trig=0.,len[2]{},xy[2]{},jac[2]{},angle[2]{};
    for(int i=0;i<=36000;++i){
        float a=static_cast<float>(-pi+2*pi*i/36000);
        float s,c;
        require(sixbar_bench::sincos_lookup(a,s,c),"trig domain");
        trig=std::max({trig,std::abs(s-std::sin(double(a))),std::abs(c-std::cos(double(a)))});
    }
    std::vector<Input> inputs;
    for(int i=0;i<=200;++i)for(int j=0;j<=120;++j){
        const double l=.200001+(.399999-.200001)*i/200;
        const double d=std::acos(l/.44),t=-1.5+3.*j/120;
        const Input q{float(t+d),float(t-d)};inputs.push_back(q);
        // 独立な倍精度ベクトル式とその偏微分（float入力値を基準にする）。
        const double a=q.q1,b=q.q2;
        const double x=.22*(std::sin(a)+std::sin(b)), y=-.22*(std::cos(a)+std::cos(b));
        const double length=std::hypot(x,y),theta=std::atan2(x,-y);
        const double dx[2]={.22*std::cos(a),.22*std::cos(b)},dy[2]={.22*std::sin(a),.22*std::sin(b)};
        for(int k=0;k<2;++k){
            const auto solver=k?sixbar_bench::lookup:sixbar_bench::standard;
            Pose p{},short_p{};
            require(solver(q.q1,q.q2,true,p),"pose domain");
            require(solver(q.q1,q.q2,false,short_p),"short domain");
            require(p.length_m==short_p.length_m&&p.theta_rad==short_p.theta_rad&&p.dlength_dq1==short_p.dlength_dq1&&short_p.foot_x_m==0&&short_p.foot_y_m==0,"short path");
            len[k]=std::max(len[k],std::abs(p.length_m-length));
            xy[k]=std::max(xy[k],std::hypot(p.foot_x_m-x,p.foot_y_m-y));
            angle[k]=std::max(angle[k],std::abs(p.theta_rad-theta));
            const double dl[2]={p.dlength_dq1,p.dlength_dq2},dt[2]={p.dtheta_dq1,p.dtheta_dq2};
            for(int m=0;m<2;++m)jac[k]=std::max({jac[k],std::abs(dl[m]-(x*dx[m]+y*dy[m])/length),std::abs(dt[m]-(x*dy[m]-y*dx[m])/(length*length))});
        }
    }
    require(trig<1e-6,"trig error");
    for(int k=0;k<2;++k){
        require(len[k]<5e-7&&xy[k]<1e-6&&jac[k]<2e-7&&angle[k]<3e-7,"pose accuracy");
        std::printf("%s: length %.9g m, XY %.9g m, J %.9g, theta %.9g rad\n",k?"LUT":"standard",len[k],xy[k],jac[k],angle[k]);
    }
    for(auto solver:{sixbar_bench::standard,sixbar_bench::lookup}){
        Pose p{};
        for(Input q: {Input{-.8f,.8f},Input{0.f,0.f},Input{4.f,0.f},Input{std::numeric_limits<float>::quiet_NaN(),0.f}}){
            p.length_m=1.f;
            require(!solver(q.q1,q.q2,true,p)&&p.length_m==0.f,"invalid pose rejection");
        }
    }
    float s,c;require(!sixbar_bench::sincos_lookup(std::numeric_limits<float>::infinity(),s,c)&&s==0&&c==0,"invalid trig");
    std::printf("PASS: %zu poses, 36001 sin/cos angles, max trig %.9g\n",inputs.size(),trig);
    for(bool foot:{false,true}){bench("standard",sixbar_bench::standard,inputs,foot);bench("LUT",sixbar_bench::lookup,inputs,foot);}
}
