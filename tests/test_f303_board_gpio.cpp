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
unsigned offWrites{};
constexpr auto enables=GPIO_PIN_5|GPIO_PIN_6;
constexpr auto healthy=GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_7;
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
    CHECK(gpio.applyOffOnly({false,false,true,true}));
    CHECK(a.ODR==GPIO_PIN_8 && b.ODR==0 && primask==0);
    CHECK(!gpio.applyOffOnly({true,false,true,true}) && a.ODR==0);
    CHECK(!gpio.applyOffOnly({false,true,true,true}));
    CHECK(!gpio.applyOffOnly({true,true,true,true}));
    CHECK(!gpio.applyOffOnly({false,false,true,false}));
    b.MODER=0;
    CHECK(!gpio.applyOffOnly({false,false,true,true}));
    CHECK(offWrites==7 && b.ODR==0 && primask==0);
    std::cout<<"PASS V3 GPIO input polarity, falling latch and OFF-only output\n";
}
