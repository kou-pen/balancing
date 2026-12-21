/* U7ハードウェアAND検証専用。通常FWの代替として使用しない。
 * 物理非常停止を「押した」状態でだけ PB5/PB6 をHighにし、U7のAND(MCU要求 & ESTOP_OK)が
 * ソフトを介さずにゲート出力をLowに保つかを、基板上の電圧で確認する。
 * 非常停止が解除(PB7=High)された瞬間に出力要求を落として停止する(リセットまで再開しない)。
 * 主電源接続中でも、押下中は電力が流れない構成で使う。解除したままの起動では出力しない。
 */
#include "stm32f3xx.h"
#include <stdint.h>

#define PRECHARGE (1u << 5)
#define MAIN_EN   (1u << 6)
#define ESTOP_OK  (1u << 7)
#define ENABLES   (PRECHARGE | MAIN_EN)

volatile uint32_t bench_ms;
/* 0 待機(押下待ち) / 1 押下確認済み(開始待ち) / 2 PB5 High / 3 休止 / 4 PB6 High / 5 正常終了 / 9 解除により中断 */
volatile uint32_t bench_stage;

static void outputs_off(void) { GPIOB->BSRR = ENABLES << 16; }
void SysTick_Handler(void) { ++bench_ms; }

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

/* 押下(Low)が続く間だけ待つ。解除を検出したら出力を落として0を返す。 */
static int wait_pressed(uint32_t duration) {
    uint32_t start = bench_ms;
    while ((uint32_t)(bench_ms - start) < duration) {
        if (estop_ok()) { outputs_off(); return 0; }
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

    /* 押下(Low)が1秒連続するまで待つ。解除のままなら何も出力しない。 */
    uint32_t since = bench_ms;
    for (;;) {
        if (estop_ok()) since = bench_ms;
        else if ((uint32_t)(bench_ms - since) >= 1000u) break;
    }
    bench_stage = 1;
    if (!wait_pressed(3000u)) goto aborted;

    bench_stage = 2; /* PB5のみ。メイン側は触らない */
    GPIOB->BSRR = PRECHARGE | (MAIN_EN << 16);
    if (!wait_pressed(4000u)) goto aborted;
    outputs_off();
    bench_stage = 3;
    if (!wait_pressed(3000u)) goto aborted;

    bench_stage = 4; /* PB6のみ */
    GPIOB->BSRR = MAIN_EN | (PRECHARGE << 16);
    if (!wait_pressed(4000u)) goto aborted;
    outputs_off();
    bench_stage = 5;
    for (;;) { __WFI(); }

aborted:
    outputs_off();
    bench_stage = 9;
    for (;;) { __WFI(); }
}
