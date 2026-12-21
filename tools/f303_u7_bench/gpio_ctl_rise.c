/* プリチャージ立上り記録専用(LiPo接続、メイン出力は無負荷またはDC-DC入力のみ)。
 * SWDでctl=1(PB5のみ)を書くと出力し、その瞬間から DRIVE_BUS / VBAT のADC生値を約1 msごとに
 * 2秒間 cap_bus[] / cap_vbat[] へ記録する。出力は最大3秒で自動Low。PB6は出力しない。 */
#include "stm32f3xx.h"
#include <stdint.h>
#define NCAP 2000u
volatile uint32_t ctl;
volatile uint32_t bench_ms;
volatile uint32_t cap_state; /* 0 待機 1 記録中 2 完了 */
volatile uint32_t cap_n;
volatile uint32_t cap_idr;
volatile uint16_t cap_bus[NCAP];
volatile uint16_t cap_vbat[NCAP];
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
    ADC1->SMPR1 = (3u << 3) | (3u << 6) | (3u << 9); /* 短めのサンプル時間(約61.5サイクル) */
}
int main(void) {
    RCC->AHBENR |= RCC_AHBENR_GPIOBEN; (void)RCC->AHBENR;
    GPIOB->BSRR = (3u << 5) << 16;
    GPIOB->MODER = (GPIOB->MODER & ~((3u << 10) | (3u << 12))) | (1u << 10) | (1u << 12);
    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000u);
    adc_init();
    uint32_t t0 = 0u, on = 0u;
    for (;;) {
        if (ctl == 1u && !on && cap_state == 0u) {
            cap_n = 0u; cap_state = 1u; t0 = bench_ms; on = 1u;
            GPIOB->BSRR = (1u << 6) << 16;
            GPIOB->BSRR = (1u << 5);
        }
        if (on) {
            uint32_t dt = bench_ms - t0;
            if (cap_state == 1u && dt >= cap_n && cap_n < NCAP) {
                cap_bus[cap_n] = (uint16_t)convert(3u);
                cap_vbat[cap_n] = (uint16_t)convert(2u);
                ++cap_n;
                if (cap_n >= NCAP) { cap_idr = GPIOB->IDR; cap_state = 2u; }
            }
            if (dt >= 3000u || ctl != 1u) {
                GPIOB->BSRR = (3u << 5) << 16;
                on = 0u; ctl = 0u;
            }
        } else {
            GPIOB->BSRR = (3u << 5) << 16;
            if (ctl != 1u) { ctl = 0u; }
        }
    }
}
