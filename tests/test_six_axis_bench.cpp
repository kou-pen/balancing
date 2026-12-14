#include "balancing/bench/SixAxisBench.hpp"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cstdio>
#include <limits>

namespace { std::uint32_t primask{}; }
std::uint32_t __get_PRIMASK(){return primask;}
void __disable_irq(){primask=1;}
void __enable_irq(){primask=0;}

namespace {
using namespace balancing;
constexpr SixAxisBenchConfig cfg{{{11,12,13,14},0xfd},
    {.3f,.3f,.3f,.3f,.25f,.25f},8,50000,12000,6000,true};
constexpr SixAxisBenchOperation start{true,false,{.1f,-.2f,.3f,-.1f,.2f,-.25f}};
struct Counts { unsigned stop{},enable{},torque{},zero{},current{}; };
struct Fixture {
    CAN_TypeDef r1{},r2{};
    CAN_HandleTypeDef h1{&r1,HAL_CAN_STATE_LISTENING},h2{&r2,HAL_CAN_STATE_LISTENING};
    CanPort p1{h1},p2{h2};
    SixAxisBench bench;
    Counts count{};
    explicit Fixture(SixAxisBenchConfig c=cfg):bench{p1,p2,c}{}
    void rx(unsigned bus,std::uint32_t id,bool ext,std::uint64_t at,unsigned dlc=8){
        auto& r=bus==1?r1:r2;
        auto& p=bus==1?p1:p2;
        assert(r.RF0R.count<3);
        r.sFIFOMailBox[r.RF0R.count++]={ext?(id<<3)|CAN_RI0R_IDE:id<<21,dlc,
                                       bus==1?0x00800080u:0u,bus==1?0x2c010080u:0u};
        p.captureInterrupt(at);
    }
    void feedback(std::uint64_t at,unsigned mode,unsigned omit=6,unsigned type=2){
        for(unsigned i=0;i<4;++i) if(i!=omit)
            rx(1,(type<<24)|(mode<<22)|((11+i)<<8)|0xfd,true,at);
        for(unsigned i=0;i<2;++i) if(i+4!=omit) rx(2,0x201+i,false,at);
    }
    void finish(std::uint64_t at,bool abort=false,unsigned onlyBus=0){
        for(unsigned bus=1;bus<=2;++bus){
            if(onlyBus && bus!=onlyBus) continue;
            auto& r=bus==1?r1:r2;
            auto& p=bus==1?p1:p2;
            for(unsigned i=0;i<3;++i){
                auto& m=r.sTxMailBox[i];
                if(!(m.TIR&CAN_TI0R_TXRQ)) continue;
                if(bus==1){
                    assert(m.TIR&CAN_TI0R_IDE);
                    const auto type=m.TIR>>27;
                    const auto id=(m.TIR>>3)&0xff;
                    assert(id>=11 && id<=14);
                    if(type==4)++count.stop;
                    else if(type==3)++count.enable;
                    else{assert(type==1);++count.torque;
                        const auto expected=Rs06Codec::encodeTorque(id,start.output[id-11]);
                        assert(expected&&((m.TIR>>3)==expected->id));}
                }else{
                    assert(!(m.TIR&CAN_TI0R_IDE) && (m.TIR>>21)==0x200 && m.TDTR==8 && m.TDHR==0);
                    if(m.TDLR){++count.current;
                        auto expected=C620Codec::encodeCurrent({start.output[4],start.output[5],0,0},.5f);
                        assert(expected);
                        std::uint32_t word{};
                        for(unsigned j=0;j<4;++j)word|=std::uint32_t{expected->data[j]}<<(8*j);
                        assert(m.TDLR==word);
                    }else ++count.zero;
                }
                m.TIR&=~CAN_TI0R_TXRQ;
                r.TSR.bits|=(CAN_TSR_TME0<<i)|((CAN_TSR_RQCP0|(abort?0u:CAN_TSR_TXOK0))<<(8*i));
            }
            p.captureInterrupt(at);
        }
    }
    BenchOperationResult poll(std::uint64_t now,bool permit=true,SixAxisBenchOperation op={}){
        const auto result=bench.poll(now,permit,op);
        for(auto* r:{&r1,&r2})for(unsigned i=0;i<3;++i)
            if(r->sTxMailBox[i].TIR&CAN_TI0R_TXRQ) r->TSR.bits&=~(CAN_TSR_TME0<<i);
        return result;
    }
    BenchState state(std::uint64_t now){return bench.summary(now).state;}
    void boot(){
        poll(0);finish(1);feedback(2,0);poll(2000);finish(2001);
        feedback(2002,0);poll(4000);finish(4001);
        assert(count.stop==4 && count.zero==3 && count.enable==0);
        assert(state(4000)==BenchState::Idle);
    }
    void begin(){
        boot();
        feedback(4002,0);
        assert(poll(6000,true,start)==BenchOperationResult::Started);
        finish(6001);feedback(6002,2);poll(8000);finish(8001);
        // 3メールボックスなので最後の軸は次周期に有効化される。
        feedback(8002,2);poll(10000);finish(10001);
        assert(state(10000)==BenchState::Pulsing);
        assert(count.enable==4 && count.torque>0 && count.current==1);
    }
};
void pulse(){
    Fixture f;f.begin();
    for(std::uint64_t now:{12000u,14000u,16000u}){
        f.feedback(now-1,2);f.poll(now);f.finish(now+1);
    }
    assert(f.count.current==4 && f.count.torque==8);
    f.feedback(17999,2);f.poll(18000);f.finish(18001);
    assert(f.state(18000)==BenchState::Stopping);
    const auto before=f.count.torque;
    f.feedback(18002,0);f.poll(20000);f.finish(20001);
    f.feedback(20002,0);f.poll(22000);f.finish(22001);
    assert(f.count.stop==8 && f.count.torque==before && f.state(22000)==BenchState::Idle);
}
void reject(){
    Fixture disabled{{}};assert(disabled.poll(0,true,start)==BenchOperationResult::Rejected);
    auto bad=cfg;bad.limits[5]=.51f;assert(!SixAxisBench::validConfig(bad));
    bad=cfg;bad.rs06.motorIds[3]=11;assert(!SixAxisBench::validConfig(bad));
    bad=cfg;bad.pulseDurationMs=201;assert(!SixAxisBench::validConfig(bad));
    Fixture f;f.boot();auto invalid=start;invalid.output[3]=std::numeric_limits<float>::quiet_NaN();
    f.feedback(4002,0);assert(f.poll(6000,true,invalid)==BenchOperationResult::Rejected);f.finish(6001);
    assert(f.poll(8000,false,start)==BenchOperationResult::Rejected);f.finish(8001);
    auto both=start;both.stop=true;
    assert(f.poll(10000,true,both)==BenchOperationResult::StopRequested);f.finish(10001);
    assert(f.count.enable==0 && f.count.current==0 && f.count.torque==0);
}
void incompleteEnable(){
    Fixture f;f.boot();f.feedback(4002,0);
    assert(f.poll(6000,true,start)==BenchOperationResult::Started);
    f.finish(6001);f.feedback(6002,2);f.poll(8000);f.finish(8001);
    // 最終軸のType3送達後に新しいType2がない。Type24の鮮度だけでは駆動不可。
    for(std::uint64_t now=10000;now<56000;now+=2000){
        f.feedback(now-1,2,3);
        f.rx(1,(24u<<24)|(2u<<22)|(14u<<8)|0xfd,true,now-1);
        f.poll(now);f.finish(now+1);
        assert(f.state(now)==BenchState::Enabling);
        assert(f.count.current==0 && f.count.torque==0);
    }
    f.feedback(55999,2,3);f.poll(56000);f.finish(56001);
    assert(f.state(56000)==BenchState::Fault && f.count.current==0 && f.count.torque==0);
}
void cancelInFlight(){
    Fixture f;f.begin();
    f.feedback(11999,2);f.poll(12000);
    // 未終端の車輪指令を保持したまま次周期に停止要求。
    f.feedback(13999,2);f.poll(14000,true,{false,true,{}});
    assert(f.state(14000)==BenchState::Stopping);
    assert(f.r2.TSR.aborts!=0);
    f.finish(14001,true);
    const auto before=f.count.current;
    f.feedback(14002,0);f.poll(16000);f.finish(16001);
    f.feedback(16002,0);f.poll(18000);f.finish(18001);
    assert(f.count.current==before && f.count.zero>0);
}
void deliveryDeadline(){
    auto longPulse=cfg;longPulse.pulseDurationMs=100;
    Fixture f{longPulse};f.begin();
    // 車輪の送信だけ未終端にする。観測が全軸正常でも送達期限で停止。
    for(std::uint64_t now:{12000u,14000u,16000u}){
        f.feedback(now-1,2);f.poll(now);f.finish(now+1,false,1);
        assert(f.state(now)==BenchState::Pulsing);
    }
    f.feedback(17999,2);f.poll(18000);
    assert(f.state(18000)==BenchState::Fault && f.r2.TSR.aborts!=0);
    f.finish(18001,true,2);f.finish(18001,false,1);
    const auto prior=f.count.current;
    f.feedback(18002,0);f.poll(20000);f.finish(20001);
    assert(f.count.current==prior && f.count.zero>0);
}
void faults(){
    Fixture f;f.begin();f.feedback(11999,2);f.poll(12000,false);f.finish(12001);
    assert(f.state(12000)==BenchState::Fault);
    auto before=f.count.torque;
    f.feedback(12002,0);f.poll(14000);f.finish(14001);
    f.feedback(14002,0);assert(f.poll(16000,true,start)==BenchOperationResult::Rejected);f.finish(16001);
    assert(f.count.stop==8 && f.count.torque==before && f.count.current==1);
    // 片側の受信欠落は全軸停止。バス復旧だけで再始動しない。
    Fixture lost;lost.begin();
    lost.r2.RF0R.flags=CAN_RF0R_FOVR0;lost.p2.captureInterrupt(11000);
    lost.poll(12000);lost.finish(12001);
    assert(lost.state(12000)==BenchState::Fault);
}
}
int main(){reject();pulse();incompleteEnable();cancelInFlight();deliveryDeadline();faults();std::puts("PASS six-axis shared CAN bench, bounded pulse and all-axis stop");}
