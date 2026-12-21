/* U7 AND検証専用(主電源を切り離して使う)。SWDでRAMのctlを書くとPB5/PB6を出力する。
 * ctl bit0=PB5, bit1=PB6。非常停止の状態に関わらず出力する(ANDの対照試験のため)。
 * 出力は最大20秒で自動的にLowへ戻り、ctlも0に戻る。 */
#include "stm32f3xx.h"
#include <stdint.h>
#ifndef AUTO_OFF_MS
#define AUTO_OFF_MS 20000u
#endif
volatile uint32_t ctl;
volatile uint32_t bench_ms;
volatile uint32_t idr_snapshot;
void SysTick_Handler(void) { ++bench_ms; }
int main(void) {
    RCC->AHBENR |= RCC_AHBENR_GPIOBEN; (void)RCC->AHBENR;
    GPIOB->BSRR = (3u << 5) << 16;
    GPIOB->MODER = (GPIOB->MODER & ~((3u << 10) | (3u << 12))) | (1u << 10) | (1u << 12);
    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000u);
    uint32_t last = 0u, since = 0u;
    for (;;) {
        uint32_t c = ctl & 3u;
        if (c != last) { last = c; since = bench_ms; }
        if (c != 0u && (uint32_t)(bench_ms - since) >= AUTO_OFF_MS) { ctl = 0u; c = 0u; last = 0u; }
        GPIOB->BSRR = ((~c & 3u) << 5) << 16;
        GPIOB->BSRR = (c & 3u) << 5;
        idr_snapshot = GPIOB->IDR;
    }
}
