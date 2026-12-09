#pragma once
#include <cstdint>
struct FakeBsrr {
    std::uint32_t* odr;
    void operator=(std::uint32_t value);
};
struct FakeBrr {
    std::uint32_t* odr;
    void operator=(std::uint32_t value);
};
struct GPIO_TypeDef {
    std::uint32_t IDR{}, ODR{}, MODER{};
    FakeBsrr BSRR{&ODR};
    FakeBrr BRR{&ODR};
};
struct EXTI_TypeDef { std::uint32_t PR{}; };
extern GPIO_TypeDef* GPIOA;
extern GPIO_TypeDef* GPIOB;
extern EXTI_TypeDef* EXTI;
constexpr std::uint16_t GPIO_PIN_3=1u<<3, GPIO_PIN_4=1u<<4, GPIO_PIN_5=1u<<5,
    GPIO_PIN_6=1u<<6, GPIO_PIN_7=1u<<7, GPIO_PIN_8=1u<<8, GPIO_PIN_9=1u<<9;
enum GPIO_PinState { GPIO_PIN_RESET=0, GPIO_PIN_SET=1 };
void HAL_GPIO_WritePin(GPIO_TypeDef*,std::uint16_t,GPIO_PinState);
std::uint32_t __get_PRIMASK();
void __disable_irq();
void __set_PRIMASK(std::uint32_t);
