// 未承認の通信設計比較専用。製品FW・HAL・ROS・SocketCANにはリンクしない。
#include <array>
#include <cstdint>
#include <optional>
#include <limits>
#include <cmath>
#include <cstdio>
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include "balancing/communication/can/ProtocolPayload.hpp"

namespace {
using balancing::CanFrame;
using balancing::protocol::readU32BE;
using balancing::protocol::readFloat32BE;
using balancing::protocol::writeU32BE;
using balancing::protocol::writeFloat32BE;
enum class Part { Single, SixFirst, SixLast };
struct Request {
    std::uint32_t ticket;
    Part kind;
    float single{};
    std::array<int,6> six{};
};

// 永続化済み上限を模擬するだけ。実機の記憶媒体、原子性、耐久性は未決定。
// 不明な値は空。工場初期値0と、記憶喪失後の0を同じものとみなさない。
struct DurableFixture {
    std::optional<std::uint32_t> highWater;
    bool writeOk=true;
    std::optional<std::uint32_t> allocate() {
        if(!highWater || !writeOk || *highWater==std::numeric_limits<std::uint32_t>::max())
            return {};
        ++*highWater; // 公開前に永続化完了を模擬する。
        return highWater;
    }
};

class Candidate {
    DurableFixture& durable_;
    std::optional<std::uint64_t> lastNow_;
    bool clockFault_{};
    struct Slot {
        std::uint32_t ticket;
        std::uint64_t deadline;
        Part kind;
        std::optional<std::array<int,3>> first;
    };
    std::optional<Slot> slot_;

    bool observe(std::uint64_t now,bool permit,bool idle,bool stop) {
        if(lastNow_ && now<*lastNow_) clockFault_=true;
        lastNow_=now;
        if(clockFault_ || !permit || !idle || stop ||
           (slot_ && now>=slot_->deadline)) slot_.reset();
        return !clockFault_ && permit && idle && !stop;
    }

    static std::optional<std::array<int,3>> decodeHalf(const CanFrame& frame) {
        // 4byte ticket + 3軸 + reserved 0。-128は予約。
        if(frame.data[7]!=0) return {};
        std::array<int,3> output{};
        for(unsigned i=0;i<3;++i){
            const int byte=frame.data[4+i];
            if(byte==128) return {};
            output[i]=byte<128?byte:byte-256;
        }
        return output;
    }
public:
    explicit Candidate(DurableFixture& durable):durable_(durable){}
    std::optional<std::uint32_t> issue(Part kind,std::uint64_t now,std::uint64_t deadline,
                                      bool permit=true,bool idle=true,bool stop=false) {
        // 受付期限はfixtureから与える。実機の期限値を決めない。
        if(!observe(now,permit,idle,stop) || slot_ || deadline<=now ||
           kind==Part::SixLast) return {};
        auto ticket=durable_.allocate();
        if(!ticket) return {};
        slot_=Slot{*ticket,deadline,kind,{}};
        return ticket;
    }
    void poll(std::uint64_t now,bool permit=true,bool idle=true,bool stop=false) {
        (void)observe(now,permit,idle,stop);
    }
    std::optional<Request> receive(Part part,const CanFrame& frame,std::uint64_t now,
                                   bool permit=true,bool idle=true,bool stop=false) {
        if(!observe(now,permit,idle,stop) || !slot_) return {};
        // 異なる枠・順序・形式も保留を破棄する候補。旧片を次の枠へ持ち越さない。
        const auto ticket=readU32BE(frame,0);
        if(!frame.extended || frame.dlc!=8 || !ticket || *ticket!=slot_->ticket){
            slot_.reset();return {};
        }
        if(slot_->kind==Part::Single && part==Part::Single){
            const auto value=readFloat32BE(frame,4);
            slot_.reset(); // 拒否後も同じ受付枠を再利用しない。
            if(!value || *value==0.0f) return {};
            return Request{*ticket,part,*value,{}};
        }
        if(slot_->kind==Part::SixFirst){
            const auto half=decodeHalf(frame);
            if(half && part==Part::SixFirst && !slot_->first){
                slot_->first=half;
                return {}; // 前半受信は開始ではない。
            }
            if(half && part==Part::SixLast && slot_->first){
                Request result{*ticket,Part::SixFirst,0,{}};
                bool nonzero=false;
                for(unsigned i=0;i<3;++i){
                    result.six[i]=(*slot_->first)[i];
                    result.six[i+3]=(*half)[i];
                    nonzero|=result.six[i]!=0 || result.six[i+3]!=0;
                }
                slot_.reset(); // 完成した同周期だけ値を返す。キュー・再送なし。
                if(nonzero) return result;
                return {};
            }
        }
        slot_.reset();
        return {};
    }
};

CanFrame single(std::uint32_t ticket,float value){
    CanFrame frame{0,{},8,true}; // 数値CAN IDは割り当てない。
    assert(writeU32BE(frame,0,ticket)&&writeFloat32BE(frame,4,value));
    return frame;
}
CanFrame half(std::uint32_t ticket,std::array<std::uint8_t,3> bytes){
    CanFrame frame{0,{},8,true};
    assert(writeU32BE(frame,0,ticket));
    for(unsigned i=0;i<3;++i) frame.data[i+4]=bytes[i];
    return frame;
}

void testSingle(){
    DurableFixture durable{0};
    Candidate c(durable);
    assert(!c.issue(Part::Single,10,20,false));
    assert(!c.issue(Part::Single,10,20,true,false));
    assert(!c.issue(Part::Single,10,20,true,true,true));
    assert(!c.issue(Part::Single,10,10));
    const auto t=c.issue(Part::Single,10,20);
    assert(t==1 && durable.highWater==t);
    assert(!c.issue(Part::Single,11,21));
    const auto f=single(*t,-.125f);
    const auto value=c.receive(Part::Single,f,19);
    assert(value && value->ticket==*t && value->single==-.125f);
    assert(!c.receive(Part::Single,f,19));
    const auto next=c.issue(Part::Single,20,30);
    assert(next==2);
    assert(!c.receive(Part::Single,f,21)); // 過去の受理済み要求
    assert(!c.receive(Part::Single,single(*next,.125f),21)); // 旧枠無効化済み
    const auto expired=c.issue(Part::Single,22,30);
    assert(expired);
    assert(!c.receive(Part::Single,single(*expired,.125f),30)); // 期限ちょうど
    const auto invalid=c.issue(Part::Single,31,40);
    auto bad=single(*invalid,.125f);
    assert(writeU32BE(bad,4,0x7fc00000)); // NaN
    assert(!c.receive(Part::Single,bad,32));
    assert(!c.receive(Part::Single,single(*invalid,.125f),33));
}
void testSix(){
    DurableFixture durable{0};
    Candidate c(durable);
    auto t=c.issue(Part::SixFirst,1,10);
    assert(t);
    auto a=half(*t,{0x81,0xff,0});
    auto b=half(*t,{1,64,127});
    assert(!c.receive(Part::SixFirst,a,2));
    const auto result=c.receive(Part::SixLast,b,3);
    assert(result && result->ticket==*t);
    assert((result->six==std::array<int,6>{-127,-1,0,1,64,127}));
    assert(!c.receive(Part::SixLast,b,4));
    // 同一枠で前半重複・順序逆転・別枠後半・期限超過・不正値を拒否。
    for(unsigned mode=0;mode<8;++mode){
        const auto now=10u+10u*mode;
        t=c.issue(Part::SixFirst,now,now+5);
        assert(t);
        a=half(*t,{1,2,3});b=half(*t,{4,5,6});
        if(mode==0) { assert(!c.receive(Part::SixLast,b,now+1)); }
        else{
            assert(!c.receive(Part::SixFirst,a,now+1));
            if(mode==1) assert(!c.receive(Part::SixFirst,a,now+2));
            if(mode==2) assert(!c.receive(Part::SixLast,half(*t-1,{4,5,6}),now+2));
            if(mode==3) c.poll(now+2,false);
            if(mode==4) c.poll(now+2,true,true,true);
            if(mode==5) c.poll(now+2,true,false);
            if(mode==6) {auto bad=b;bad.data[4]=128;assert(!c.receive(Part::SixLast,bad,now+2));}
            if(mode==7) c.poll(now+5);
        }
        // 期限切れに頼らず、異常直後の有効期限内の再入力も拒否する。
        assert(!c.receive(Part::SixLast,b,now+(mode==7?5u:3u)));
        assert(!c.receive(Part::SixFirst,a,now+6));
    }
    t=c.issue(Part::SixFirst,100,110);
    assert(t);
    assert(!c.receive(Part::SixFirst,half(*t,{0,0,0}),101));
    assert(!c.receive(Part::SixLast,half(*t,{0,0,0}),102));
}
void testRestart(){
    DurableFixture durable{0};
    Candidate old(durable);
    auto t=old.issue(Part::SixFirst,1,10);
    assert(t && !old.receive(Part::SixFirst,half(*t,{1,2,3}),2));
    // 新しいインスタンスでも永続上限を使う。旧後半・旧前半は成立しない。
    Candidate restarted(durable);
    const auto next=restarted.issue(Part::SixFirst,0,10);
    assert(next && *next>*t);
    assert(!restarted.receive(Part::SixLast,half(*t,{4,5,6}),1));
    assert(!restarted.receive(Part::SixFirst,half(*next,{1,2,3}),2));
    assert(!restarted.receive(Part::SixLast,half(*next,{4,5,6}),3));
    const auto valid=restarted.issue(Part::Single,4,10);
    assert(valid && *valid>*next);
    restarted.poll(3); // 逆行はこの起動中ラッチ
    assert(!restarted.receive(Part::Single,single(*valid,.125f),5));
    assert(!restarted.issue(Part::Single,6,12));
    DurableFixture missing{};
    Candidate missingStore(missing);
    assert(!missingStore.issue(Part::Single,1,2));
    DurableFixture failed{5,false};
    Candidate failedStore(failed);
    assert(!failedStore.issue(Part::Single,1,2) && failed.highWater==5);
    DurableFixture last{std::numeric_limits<std::uint32_t>::max()-1};
    Candidate exhausted(last);
    auto final=exhausted.issue(Part::Single,1,10);
    assert(final==std::numeric_limits<std::uint32_t>::max());
    exhausted.poll(2,false);
    assert(!exhausted.issue(Part::Single,3,10)); // 0へ周回しない
}
}
int main(){
    testSingle();testSix();testRestart();
    std::puts("PASS host-only ticket candidate: one-shot, split atomicity, expiry, stop, restart and exhaustion");
}
