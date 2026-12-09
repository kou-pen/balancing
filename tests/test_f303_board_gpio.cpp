#include "balancing/power/F303BoardGpio.hpp"
#include "main.h"
#include <cstdlib>
#include <iostream>
using namespace balancing::power;
#define CHECK(x) do { if (!(x)) { std::cerr << "line " << __LINE__ << ": " << #x << '\n'; std::exit(1); } } while(false)
namespace {
GPIO_TypeDef a,b;
EXTI_TypeDef e;
std::uint32_t primask{};
unsigned offWrites{}, activeWrites{};
bool edgeDuringWrite{}, ignoreWrite{}, allowCommit=true;
unsigned guardCalls{}, rejectAt{};
constexpr auto enables=GPIO_PIN_5|GPIO_PIN_6;
constexpr auto healthy=GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_7;
bool commit(void*) noexcept {
    CHECK(primask==1);
    ++guardCalls;
    return allowCommit && (!rejectAt || guardCalls<rejectAt);
}
}
void FakeBsrr::operator=(std::uint32_t value) {
    CHECK(primask==1 && odr==&b.ODR);
    const auto set=value & 0xffffu;
    const auto reset=value >> 16;
    // 両ENのみ、setとresetは排他的で全ピンを一度に指定。
    CHECK((set|reset)==enables && !(set&reset) && set);
    ++activeWrites;
    if (!ignoreWrite) *odr=(*odr & ~reset)|set;
    // IRQは停止中でも外部信号の立下りを模擬できる。
    if (edgeDuringWrite) e.PR|=GPIO_PIN_7;
}
void FakeBrr::operator=(std::uint32_t value) {
    CHECK(odr==&b.ODR && value==enables);
    ++offWrites;
    *odr &= ~value;
}
GPIO_TypeDef* GPIOA=&a;
GPIO_TypeDef* GPIOB=&b;
EXTI_TypeDef* EXTI=&e;
std::uint32_t __get_PRIMASK(){return primask;}
void __disable_irq(){primask=1;}
void __set_PRIMASK(std::uint32_t p){primask=p;}
void HAL_GPIO_WritePin(GPIO_TypeDef* port,std::uint16_t pins,GPIO_PinState state){
    CHECK(primask==1);
    if(port==GPIOB){
        // ENは必ず両方を一度にLowへ。いかなる能動出力も許容しない。
        CHECK(pins==enables && state==GPIO_PIN_RESET);
        ++offWrites;
    }else CHECK(port==GPIOA && pins==GPIO_PIN_8);
    if(state==GPIO_PIN_SET)port->ODR|=pins;else port->ODR&=~static_cast<std::uint32_t>(pins);
}
int main(){
    F303BoardGpio gpio;
    b.MODER=(1u<<10)|(1u<<12);
    b.IDR=healthy|GPIO_PIN_9;
    primask=1;
    auto r=gpio.takeInputs();
    CHECK(r.estopOk && !r.hardwareFault && r.brakeActive);
    b.IDR=GPIO_PIN_4|GPIO_PIN_7;
    r=gpio.takeInputs(); CHECK(r.estopOk && r.hardwareFault && !r.brakeActive);
    b.IDR=healthy & ~GPIO_PIN_7;
    r=gpio.takeInputs(); CHECK(!r.estopOk && !r.hardwareFault);
    b.IDR=healthy; primask=0;
    b.ODR=enables;
    gpio.captureFalling(GPIO_PIN_3|GPIO_PIN_7);
    CHECK(b.ODR==0 && offWrites==1 && primask==0);
    primask=1; r=gpio.takeInputs();
    CHECK(!r.estopOk && r.hardwareFault); // すでにHighでも短い停止は保存。
    r=gpio.takeInputs(); CHECK(r.estopOk && !r.hardwareFault);
    e.PR=GPIO_PIN_4; r=gpio.takeInputs();
    CHECK(r.hardwareFault && e.PR==GPIO_PIN_4); // IRQ保留を勝手に消さない。
    e.PR=0; primask=0;
    gpio.captureFalling(GPIO_PIN_9); CHECK(offWrites==1);
    CHECK(gpio.apply({false,false,true,true}));
    CHECK(a.ODR==GPIO_PIN_8 && b.ODR==0 && primask==0);
    CHECK(!gpio.apply({true,false,true,true}) && a.ODR==0);
    CHECK(!gpio.apply({false,true,true,true}));
    CHECK(!gpio.apply({true,true,true,true}));
    CHECK(!gpio.apply({false,false,true,false}));
    b.MODER=0;
    CHECK(!gpio.apply({false,false,true,true}));
    CHECK(b.ODR==0 && primask==0 && activeWrites==0);
    // 明示許可は人工fixtureのみ。既定オブジェクトはガードが成立してもON禁止。
    b.MODER=(1u<<10)|(1u<<12);
    CHECK(!gpio.apply({true,false,true,true},commit) && activeWrites==0);
    F303BoardGpio active(true);
    CHECK(!active.apply({true,false,true,true})); // 追加ガード必須
    CHECK(active.apply({true,false,true,true},commit) && b.ODR==GPIO_PIN_5);
    CHECK(active.apply({true,true,true,true},commit) && b.ODR==enables);
    CHECK(active.apply({false,true,true,true},commit) && b.ODR==GPIO_PIN_6);
    CHECK(activeWrites==3 && primask==0);
    // 送信・IWDG更新直前の再確認は、当該周期で適用した出力と一致する必要がある。
    primask=1;
    CHECK(active.matchesApplied({false,true,true,true}));
    CHECK(!active.matchesApplied({true,true,true,true}));
    CHECK(!active.matchesApplied({false,true,true,false}));
    e.PR=GPIO_PIN_7;
    CHECK(!active.matchesApplied({false,true,true,true}));
    active.forceOff();
    CHECK(active.matchesApplied({false,false,false,true})); // 正常FAULT保持
    CHECK(!active.matchesApplied({false,true,true,true}));
    e.PR=0; primask=0;
    // 現在Low、未消費IRQ、保留EXTIはそれぞれ能動要求を拒否する。
    for (auto pin : {GPIO_PIN_3,GPIO_PIN_4,GPIO_PIN_7}) {
        b.IDR=healthy & ~pin;
        CHECK(!active.apply({true,false,true,true},commit) && b.ODR==0);
        b.IDR=healthy;
        active.captureFalling(pin);
        CHECK(!active.apply({false,true,true,true},commit) && b.ODR==0);
        primask=1; (void)active.takeInputs(); primask=0;
        e.PR=pin;
        CHECK(!active.apply({true,true,true,true},commit) && b.ODR==0);
        e.PR=0;
    }
    CHECK(activeWrites==3);
    allowCommit=false;
    CHECK(!active.apply({true,false,true,true},commit) && b.ODR==0);
    CHECK(active.apply({false,false,true,true},commit)); // OFFは停止中も適用
    allowCommit=true;
    guardCalls=0; rejectAt=2;
    CHECK(!active.apply({true,true,true,true},commit) && b.ODR==0 && activeWrites==4);
    rejectAt=0; edgeDuringWrite=true;
    CHECK(!active.apply({false,true,true,true},commit) && b.ODR==0 && activeWrites==5);
    edgeDuringWrite=false; e.PR=0;
    ignoreWrite=true;
    CHECK(!active.apply({true,false,true,true},commit) && b.ODR==0 && activeWrites==6);
    ignoreWrite=false;
    primask=1;
    CHECK(active.apply({true,false,true,true},commit) && primask==1);
    CHECK(active.apply({false,false,false,true}) && b.ODR==0 && primask==1);
    primask=0;
    std::cout<<"PASS V3 GPIO polarity, OFF default, atomic apply and late stop rejection\n";
}
