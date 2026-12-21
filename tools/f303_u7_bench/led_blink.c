/* 生存確認専用。LED_STATUS(PA8)を2 Hzで点滅する。PB5/PB6は常にLowのまま、他は触らない。 */
#include "stm32f3xx.h"
#include <stdint.h>
volatile uint32_t bench_ms;
void SysTick_Handler(void) { ++bench_ms; }
int main(void) {
    RCC->AHBENR |= RCC_AHBENR_GPIOAEN | RCC_AHBENR_GPIOBEN;
    (void)RCC->AHBENR;
    GPIOB->BSRR = (3u << 5) << 16;
    GPIOA->MODER = (GPIOA->MODER & ~(3u << 16)) | (1u << 16);
    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000u);
    for (;;) {
        GPIOB->BSRR = (3u << 5) << 16;
        if (((bench_ms / 250u) & 1u) != 0u) GPIOA->BSRR = 1u << 8; else GPIOA->BSRR = 1u << 24;
    }
}
