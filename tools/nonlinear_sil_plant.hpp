#pragma once
#if defined(__arm__) || defined(__thumb__)
#error "Host-only nonlinear plant"
#endif
#include <array>
#include <cmath>
#include <algorithm>
#include <stdexcept>

namespace nonlinear_sil {
// 対称4自由度の数学候補。x_bはWebと同じ仮想車輪座標であり、
// 伸縮時の実leg6相対エンコーダを表すものではない。
using State=std::array<double,8>; // theta,rate,xb,vb,pitch,rate,L,Ldot
using V2=std::array<double,2>;
using V4=std::array<double,4>;
struct Mass {double kg,x,y,izz;};
struct Model {
    double length,eq,radius,bodyHeight,bodyInertia,wheelInertia;
    std::array<Mass,10> masses; // 左右合計、最後は車体
    double supportEach;
};
constexpr double gravity=9.80665, dt=.002;
inline V2 operator+(V2 a,V2 b){return {a[0]+b[0],a[1]+b[1]};}
inline V2 operator-(V2 a,V2 b){return {a[0]-b[0],a[1]-b[1]};}
inline V2 operator*(double a,V2 b){return {a*b[0],a*b[1]};}
inline V2 rotate(double t,V2 a){return {std::cos(t)*a[0]-std::sin(t)*a[1],std::sin(t)*a[0]+std::cos(t)*a[1]};}
// CAD幾何はc=cos(delta),z=sin(delta)に線形。同じ写像を時間・長さ微分へ適用。
inline std::array<V2,10> offsets(double c,double z){
    const V2 u{z,-c},v{-z,-c}, B=.120*v,D=.120*u,C=B+D,E=D-.100*v,G=.220*u,W=G+.220*v;
    const auto rot=[&](double x,double y){return V2{z*x+c*y,-c*x+z*y};};
    const auto sa=rot(.0095506,-.0541644),sb=W-.168*v;
    return {rot(.070685,-.004214)-W,C-.110328*v-W,E+.050*u-W,.036827*v-W,
            B+.060*u-W,-.154177*v,-.5*W,.5*(sa+sb)-W,V2{0,0},-1.*W};
}
inline V4 solve(std::array<V4,4> m,V4 b){
    // 部分ピボット付き。計算不能な状態をゼロ加速度として扱わない。
    for(unsigned i=0;i<4;++i){
        unsigned p=i;for(unsigned j=i+1;j<4;++j)if(std::abs(m[j][i])>std::abs(m[p][i]))p=j;
        std::swap(m[i],m[p]);std::swap(b[i],b[p]);
        const double pivot=m[i][i];if(!std::isfinite(pivot)||std::abs(pivot)<1e-12)throw std::runtime_error("singular mass");
        for(unsigned k=i;k<4;++k)m[i][k]/=pivot;
        b[i]/=pivot;
        for(unsigned j=0;j<4;++j)if(j!=i){
            const double f=m[j][i];for(unsigned k=i;k<4;++k)m[j][k]-=f*m[i][k];b[j]-=f*b[i];
        }
    }
    for(double x:b)if(!std::isfinite(x))throw std::runtime_error("nonfinite acceleration");
    return b;
}
inline double springEach(double L){
    const double d=std::acos(L/.44),x=.220-.0095506,y=.0541644,c=std::cos(2*d),s=std::sin(2*d);
    const double ell=std::hypot(x+.052*c,y-.052*s),comp=(.263-ell)/.1;
    if(comp<0||comp>1)throw std::runtime_error("spring domain");
    return 350*(1+.27*comp)*.104*(x*s+y*c)/(.44*std::sin(d)*ell);
}
inline State derivative(const Model& m,const State& s,double wheel,double hip,double axial,double push){
    const auto t=s[0],w=s[1],ph=s[4],v=s[5],L=s[6],Ld=s[7],r=m.radius,h=m.bodyHeight;
    if(!(L>=.2&&L<=.4))throw std::out_of_range("leg domain");
    const double c=L/.44,z=std::sqrt(1-c*c),cd=Ld/.44,zd=-c*cd/z,zdd=-cd*cd/(z*z*z);
    const auto pos=offsets(c,z), vel=offsets(cd,zd),acc=offsets(0,zdd),jac=offsets(1/.44,-c/(.44*z));
    std::array<V4,4> M{};V4 rhs{hip,wheel/r,hip,axial};
    auto addInertia=[&](double j,const V4& J,double bias){
        for(unsigned k=0;k<4;++k){rhs[k]-=j*J[k]*bias;for(unsigned l=0;l<4;++l)M[k][l]+=j*J[k]*J[l];}
    };
    // q=[theta,xb,pitch,L]。絶対位置のJacobianと既知速度項から
    // M(q) qdd = Q - sum(m J^T (Jdot*qdot+g)) を直接4行で組み立てる。
    for(unsigned i=0;i<m.masses.size();++i){
        const auto& a=m.masses[i];const bool body=i==m.masses.size()-1;
        const auto [x,y]=rotate(t,pos[i]);const auto [jx,jy]=rotate(t,jac[i]);
        const auto [vx,vy]=vel[i];const auto [ax,ay]=acc[i];
        const auto [lx,ly]=rotate(t,{ax-2*w*vy,ay+2*w*vx});
        const V4 Jx{-r-y,1,body?h*std::cos(ph):0,jx},Jy{x,0,body?-h*std::sin(ph):0,jy};
        const double cx=lx-x*w*w-(body?h*std::sin(ph)*v*v:0),
                     cy=ly-y*w*w-(body?h*std::cos(ph)*v*v:0);
        for(unsigned k=0;k<4;++k){
            rhs[k]-=a.kg*(Jx[k]*cx+Jy[k]*(cy+gravity));
            if(body)rhs[k]+=Jx[k]*push;
            for(unsigned l=0;l<4;++l)M[k][l]+=a.kg*(Jx[k]*Jx[l]+Jy[k]*Jy[l]);
        }
        const double sign=i%2==0?1.:-1.;
        addInertia(a.izz,{1,0,0,i<6?-sign/(.44*z):0},i<6?-sign*c*cd*cd/(z*z*z):0);
    }
    addInertia(m.bodyInertia,{0,0,1,0},0);
    addInertia(2*m.wheelInertia,{-1,1/r,0,0},0);
    const auto a=solve(M,rhs);
    return {s[1],a[0],s[3],a[1],s[5],a[2],Ld,a[3]};
}
inline State step(const Model& m,const State& s,double wheel,double a,double b,bool gas,double push){
    // 保持するのは関節トルク。各RK段階の現在Lから仮想力を再計算。
    // a,bは片脚機構軸、左右同値。脚長の境界を強制クランプしない。
    const auto f=[&](const State& x){
        if(!(x[6]>=.2&&x[6]<=.4))throw std::out_of_range("leg domain");
        const double d=.22*std::sqrt(1-std::pow(x[6]/.44,2));
        return derivative(m,x,wheel,2*(a+b),(b-a)/d+(gas?2*springEach(x[6]):0),push);
    };
    const auto add=[](State x,const State& k,double h){for(unsigned i=0;i<8;++i)x[i]+=h*k[i];return x;};
    const auto k1=f(s),k2=f(add(s,k1,dt/2)),k3=f(add(s,k2,dt/2)),k4=f(add(s,k3,dt));
    State out=s;for(unsigned i=0;i<8;++i)out[i]+=dt*(k1[i]+2*k2[i]+2*k3[i]+k4[i])/6;
    if(!(out[6]>=.2&&out[6]<=.4))throw std::out_of_range("leg domain");
    for(auto v:out)if(!std::isfinite(v))throw std::runtime_error("state nonfinite");
    return out;
}
}