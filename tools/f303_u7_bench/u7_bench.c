/* USB給電・主電源物理切離し専用。通常FWの代替として使用しない。
 * PB5/PB6を一度にHighにしない。起動後の非常停止操作を開始意図として使う。
 * U7のハードウェア非常停止経路は変更しない。
 */
#include "stm32f3xx.h"
#include <stdint.h>

#define PRECHARGE (1u << 5)
#define MAIN_EN   (1u << 6)
#define ESTOP_OK  (1u << 7)
#define ENABLES   (PRECHARGE | MAIN_EN)

volatile uint32_t bench_ms;
volatile uint32_t bench_stage; /* 0: 待機, 1: 開始待ち, 2: PB5, 3: 休止, 4: PB6, 5: 終了 */

static void outputs_off(void) { GPIOB->BSRR = ENABLES << 16; }

void SysTick_Handler(void) { ++bench_ms; }

/* 例外時は出力要求を解除する。GPIOクロックが未開始なら触れない。 */
static void stop_on_exception(void) {
    if (RCC->AHBENR & RCC_AHBENR_GPIOBEN) outputs_off();
    for (;;) { __NOP(); }
}
void HardFault_Handler(void) { stop_on_exception(); }
void MemManage_Handler(void) { stop_on_exception(); }
void BusFault_Handler(void) { stop_on_exception(); }
void UsageFault_Handler(void) { stop_on_exception(); }
void NMI_Handler(void) { stop_on_exception(); }

static int estop_ok(void) { return (GPIOB->IDR & ESTOP_OK) != 0u; }

/* 解除状態が続く間だけ次の段階へ進む。停止後はリセットまで再開しない。 */
static int wait_with_stop(uint32_t duration) {
    uint32_t start = bench_ms;
    while ((uint32_t)(bench_ms - start) < duration) {
        if (!estop_ok()) { outputs_off(); return 0; }
    }
    return 1;
}

int main(void) {
    RCC->AHBENR |= RCC_AHBENR_GPIOBEN;
    (void)RCC->AHBENR;
    outputs_off();
    GPIOB->MODER = (GPIOB->MODER & ~((3u << 10) | (3u << 12) | (3u << 14))) |
                   (1u << 10) | (1u << 12);
    GPIOB->OTYPER &= ~ENABLES;
    GPIOB->PUPDR &= ~((3u << 10) | (3u << 12) | (3u << 14));
    SystemCoreClockUpdate();
    if (SysTick_Config(SystemCoreClock / 1000u)) stop_on_exception();

    /* 起動時の状態を操作と誤認しない。解除→押下→解除を各100ms確認する。 */
    unsigned phase = 0;
    uint32_t stable_since = bench_ms;
    int previous = estop_ok();
    while (phase < 3u) {
        int now = estop_ok();
        if (now != previous) { previous = now; stable_since = bench_ms; }
        if ((uint32_t)(bench_ms - stable_since) >= 100u) {
            if ((phase == 0u && now) || (phase == 1u && !now) ||
                (phase == 2u && now)) ++phase;
        }
    }
    bench_stage = 1;
    if (!wait_with_stop(3000u)) goto done;
    for (unsigned cycle = 0; cycle < 3u; ++cycle) {
        if (!estop_ok()) goto done;
        bench_stage = 2;
        GPIOB->BSRR = PRECHARGE | (MAIN_EN << 16);
        if (!wait_with_stop(10000u)) goto done;
        outputs_off();
        bench_stage = 3;
        if (!wait_with_stop(5000u)) goto done;
        if (!estop_ok()) goto done;
        bench_stage = 4;
        GPIOB->BSRR = MAIN_EN | (PRECHARGE << 16);
        if (!wait_with_stop(10000u)) goto done;
        outputs_off();
        bench_stage = 3;
        if (!wait_with_stop(5000u)) goto done;
    }
done:
    outputs_off();
    bench_stage = 5;
    for (;;) { __WFI(); }
}
