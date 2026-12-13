#pragma once
#if defined(__arm__) || defined(__thumb__)
#error "Host-only CAN plant fixture"
#endif
#include "../../tools/nonlinear_sil_plant.hpp"
#include "balancing/app/ApplicationObservation.hpp"
#include "balancing/communication/can/MotorFramePlan.hpp"
#include <cassert>
#include <deque>

namespace nonlinear_can {
#include "nonlinear_can_fixture.inc"
constexpr double pi=3.14159265358979323846, ratio=19.2, legRatio=1.5, kt=.5;
inline double direction(unsigned side){return side?-1.:1.;}
inline unsigned quantize(double x,double limit){
    assert(std::isfinite(x)&&std::abs(x)<=limit);
    return unsigned(std::lround((x+limit)*65535/(2*limit)));
}
inline void put(balancing::CanFrame& f,unsigned i,unsigned value){
    f.data[i]=std::uint8_t(value>>8);f.data[i+1]=std::uint8_t(value);
}
inline unsigned get(const balancing::CanFrame& f,unsigned i){return unsigned(f.data[i])*256+f.data[i+1];}
inline int signedWord(unsigned v){return v<32768?int(v):int(v)-65536;}
inline bool assist(const balancing::ControlSnapshot& s,std::array<float,4>& out) noexcept{
    try{
        for(unsigned side=0;side<2;++side){
            const auto& e=s.legs[side].mechanism;
            std::array<float,2> a{};
            if(!balancing::LegKinematics::virtualToJointTorque(e,float(nonlinear_sil::springEach(e.lengthM)),0,a))return false;
            out[2*side]=a[0];out[2*side+1]=a[1];
        }
        return true;
    }catch(...){return false;}
}
struct Peer {
    nonlinear_sil::State x{canPlant.eq+3*pi/180,0,0,0,3*pi/180,0,canPlant.length,0};
    std::array<bool,4> enabled{};
    std::array<double,4> motorTorque{};
    std::array<double,2> current{};
    std::array<unsigned,4> torqueCount{},enableCount{},stopCount{};
    unsigned currentCount{},nonzeroCurrentCount{};
    std::deque<std::array<double,4>> legDelay{3,std::array<double,4>{}};
    std::deque<std::array<double,2>> wheelDelay{2,std::array<double,2>{}};
    bool gas{};
    explicit Peer(bool installed):gas(installed){}
    // 模擬Tx成功したメールボックスのフレームを外部機器として解釈する。
    // Previewから出力を読まない。異常/中止/未完了はこの関数へ渡さない。
    void delivered(const balancing::CanFrame& f){
        if(f.extended){
            const auto type=f.id>>24,id=f.id&255u;
            assert(id>=11&&id<=14&&f.dlc==8);
            const auto axis=id-11;
            if(type==3){enabled[axis]=true;++enableCount[axis];return;}
            if(type==4){enabled[axis]=false;motorTorque[axis]=0;++stopCount[axis];return;}
            assert(type==1&&enabled[axis]);
            assert(get(f,0)==0x8000&&get(f,2)==0x8000&&get(f,4)==0&&get(f,6)==0);
            motorTorque[axis]=double((f.id>>8)&65535u)*72/65535-36;
            assert(std::abs(motorTorque[axis])<=12+72./65535);++torqueCount[axis];
        }else{
            assert(f.id==0x200&&f.dlc==8&&get(f,4)==0&&get(f,6)==0);
            for(unsigned i=0;i<2;++i){current[i]=signedWord(get(f,2*i))*20./16384;assert(std::abs(current[i])<=6+20./16384);}
            ++currentCount;if(current[0]!=0||current[1]!=0)++nonzeroCurrentCount;
        }
    }
    balancing::CanFrame legReport(unsigned axis) const{
        const double d=std::acos(x[6]/.44),dr=-x[7]/(.44*std::sin(d));
        const double sign=direction(axis/2),phase=axis%2?-1.:1.;
        const double angle=(axis%2?-.2:.1)+legRatio*sign*(x[0]+x[4]+phase*d);
        const double rate=legRatio*sign*(x[1]+x[5]+phase*dr);
        balancing::CanFrame f{(2u<<24)|(unsigned(enabled[axis]?2:0)<<22)|((11u+axis)<<8)|0x5au,{},8,true};
        put(f,0,quantize(angle,4*pi));put(f,2,quantize(rate,50));
        put(f,4,quantize(motorTorque[axis],36));put(f,6,300);
        return f;
    }
    balancing::CanFrame wheelReport(unsigned side) const{
        const auto sign=direction(side);
        const auto counts=std::llround(sign*x[2]*ratio*8192/(2*pi*canPlant.radius));
        const auto rpm=std::lround(sign*x[3]*ratio*60/(2*pi*canPlant.radius));
        assert(std::abs(rpm)<32768);
        balancing::CanFrame f{0x201u+side,{},8,false};
        put(f,0,unsigned((counts%8192+8192)%8192));put(f,2,std::uint16_t(rpm));put(f,4,std::uint16_t(std::lround(current[side]*16384/20)));f.data[6]=30;
        return f;
    }
    void step(double push){
        // 通信周期で保持した実フレーム値を、追加の人工2/3tick遅延へ通す。
        legDelay.push_back(motorTorque);wheelDelay.push_back(current);
        const auto l=legDelay.front();const auto w=wheelDelay.front();legDelay.pop_front();wheelDelay.pop_front();
        const double a=(l[0]-l[2])*legRatio/2,b=(l[1]-l[3])*legRatio/2;
        const double tw=(w[0]-w[1])*kt;
        // 左右対称近似。量子化でわずかな差は平均し、別のRoll/Yawを捏造しない。
        x=nonlinear_sil::step(canPlant,x,tw,a,b,gas,push);
    }
};
inline float speed(unsigned tick){
    const float t=tick*.002f;
    if(t<1)return 0;
    if(t<2)return .25f*(t-1);
    if(t<4)return .25f;
    if(t<5)return .25f*(5-t);
    if(t<8)return 0;
    if(t<9)return -.25f*(t-8);
    if(t<11)return -.25f;
    if(t<12)return -.25f*(12-t);
    return 0;
}
}
