/* 実電力の非常停止遮断検証用(無負荷・J4取外し・LiPo接続で使う)。
 * SWDでctl=2(PB6のみ)を書いた後、物理非常停止が押された(PB7 Low)瞬間から、
 * DRIVE_BUSのADCを10msごとに3秒間 cap[] に記録する。PB6の要求はFWが保持し続ける
 * (バスが落ちるならソフトではなくハードウェアANDによる遮断)。出力は最大90秒で自動Low。 */
#include "stm32f3xx.h"
#include <stdint.h>
#define AUTO_OFF_MS 90000u
#define NCAP 300u
volatile uint32_t ctl;
volatile uint32_t bench_ms;
volatile uint32_t idr_snapshot;
volatile uint32_t adc[4];
volatile uint32_t cap_state;   /* 0 待機 1 記録中 2 完了 */
volatile uint32_t cap_n;
volatile uint32_t cap_pre_bus; /* 押下直前のDRIVE_BUS */
volatile uint32_t cap_pb6_req; /* 記録終了時点でPB6出力要求(ODR)が保持されていたか */
volatile uint16_t cap[NCAP];
void SysTick_Handler(void) { ++bench_ms; }

static uint32_t convert(uint32_t ch) {
    ADC1->SQR1 = (ch << 6);
    ADC1->CR |= ADC_CR_ADSTART;
    uint32_t guard = 200000u;
    while (!(ADC1->ISR & ADC_ISR_EOC)) { if (--guard == 0u) return 0xFFFFu; }
    return ADC1->DR & 0xFFFu;
}
static void adc_init(void) {
    RCC->AHBENR |= RCC_AHBENR_ADC12EN | RCC_AHBENR_GPIOAEN; (void)RCC->AHBENR;
    GPIOA->MODER |= (3u << 0) | (3u << 2) | (3u << 4);
    ADC12_COMMON->CCR = (1u << ADC12_CCR_CKMODE_Pos);
    ADC1->CR = 0u; ADC1->CR = ADC_CR_ADVREGEN_0;
    for (volatile uint32_t i = 0; i < 2000u; ++i) { __NOP(); }
    ADC1->CR |= ADC_CR_ADCAL; while (ADC1->CR & ADC_CR_ADCAL) { }
    ADC1->ISR = ADC_ISR_ADRDY; ADC1->CR |= ADC_CR_ADEN;
    while (!(ADC1->ISR & ADC_ISR_ADRDY)) { }
    ADC1->SMPR1 = (7u << 3) | (7u << 6) | (7u << 9);
}
int main(void) {
    RCC->AHBENR |= RCC_AHBENR_GPIOBEN; (void)RCC->AHBENR;
    GPIOB->BSRR = (3u << 5) << 16;
    GPIOB->MODER = (GPIOB->MODER & ~((3u << 10) | (3u << 12))) | (1u << 10) | (1u << 12);
    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000u);
    adc_init();
    uint32_t last = 0u, since = 0u, t_cap = 0u;
    for (;;) {
        uint32_t c = ctl & 3u;
        if (c != last) { last = c; since = bench_ms; }
        if (c != 0u && (uint32_t)(bench_ms - since) >= AUTO_OFF_MS) { ctl = 0u; c = 0u; last = 0u; }
        GPIOB->BSRR = ((~c & 3u) << 5) << 16;
        GPIOB->BSRR = (c & 3u) << 5;
        adc[0] = convert(1u); adc[1] = convert(2u); adc[2] = convert(3u); ++adc[3];
        uint32_t idr = GPIOB->IDR;
        idr_snapshot = idr;
        if (cap_state == 0u && c == 2u) {
            if ((idr & (1u << 7)) == 0u) { cap_state = 1u; t_cap = bench_ms; cap_n = 0u; }
            else { cap_pre_bus = adc[2]; }
        } else if (cap_state == 1u) {
            if ((uint32_t)(bench_ms - t_cap) >= (cap_n * 10u) && cap_n < NCAP) {
                cap[cap_n++] = (uint16_t)adc[2];
                if (cap_n >= NCAP) { cap_pb6_req = (GPIOB->ODR >> 6) & 1u; cap_state = 2u; }
            }
        }
    }
}
