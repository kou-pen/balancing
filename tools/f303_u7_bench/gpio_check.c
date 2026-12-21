/* ピン健全性確認専用(主電源を切り離して使う)。PB5/PB6を順にHighにしIDRを読み戻して記録する。
 * 結果は res[]。終了後は両方Lowで待機(WFIは使わない)。 */
#include "stm32f3xx.h"
#include <stdint.h>
volatile uint32_t res[8]; /* 0:全Low 1:PB5 High 2:PB6 High 3:全Low 4:終了マーク */
static void settle(void) { for (volatile uint32_t i = 0; i < 20000u; ++i) { __NOP(); } }
int main(void) {
    RCC->AHBENR |= RCC_AHBENR_GPIOBEN; (void)RCC->AHBENR;
    GPIOB->BSRR = (3u << 5) << 16;
    GPIOB->MODER = (GPIOB->MODER & ~((3u << 10) | (3u << 12))) | (1u << 10) | (1u << 12);
    settle(); res[0] = GPIOB->IDR;
    GPIOB->BSRR = (1u << 5); settle(); res[1] = GPIOB->IDR; GPIOB->BSRR = (1u << 5) << 16;
    GPIOB->BSRR = (1u << 6); settle(); res[2] = GPIOB->IDR; GPIOB->BSRR = (1u << 6) << 16;
    settle(); res[3] = GPIOB->IDR; res[4] = 0xC0DEu;
    for (;;) { GPIOB->BSRR = (3u << 5) << 16; }
}
