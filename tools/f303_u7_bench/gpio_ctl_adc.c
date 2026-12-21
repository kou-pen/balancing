/* プリチャージ試験用(試験FW内で完結)。SWDでctlを書くとPB5/PB6を出力し、
 * PA0 IMON / PA1 VBAT / PA2 DRIVE_BUS の生値を連続で adc[0..2] に記録する。
 * ctl bit0=PB5, bit1=PB6。出力は最大5秒で自動的にLowへ戻りctlも0に戻る。 */
#include "stm32f3xx.h"
#include <stdint.h>
#define AUTO_OFF_MS 5000u
volatile uint32_t ctl;
volatile uint32_t bench_ms;
volatile uint32_t idr_snapshot;
volatile uint32_t adc[4]; /* [0]IMON [1]VBAT [2]DRIVE_BUS [3]更新カウンタ */
void SysTick_Handler(void) { ++bench_ms; }

static uint32_t convert(uint32_t ch) {
    ADC1->SQR1 = (ch << 6); /* L=0, SQ1=ch */
    ADC1->CR |= ADC_CR_ADSTART;
    uint32_t guard = 200000u;
    while (!(ADC1->ISR & ADC_ISR_EOC)) { if (--guard == 0u) return 0xFFFFu; }
    return ADC1->DR & 0xFFFu;
}
static void adc_init(void) {
    RCC->AHBENR |= RCC_AHBENR_ADC12EN | RCC_AHBENR_GPIOAEN; (void)RCC->AHBENR;
    GPIOA->MODER |= (3u << 0) | (3u << 2) | (3u << 4); /* PA0..2 アナログ */
    ADC12_COMMON->CCR = (1u << ADC12_CCR_CKMODE_Pos);   /* HCLK/1 同期 */
    ADC1->CR = 0u;
    ADC1->CR = ADC_CR_ADVREGEN_0;
    for (volatile uint32_t i = 0; i < 2000u; ++i) { __NOP(); }
    ADC1->CR |= ADC_CR_ADCAL;
    while (ADC1->CR & ADC_CR_ADCAL) { }
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    while (!(ADC1->ISR & ADC_ISR_ADRDY)) { }
    ADC1->SMPR1 = (7u << 3) | (7u << 6) | (7u << 9); /* IN1..IN3 長いサンプル時間 */
}
int main(void) {
    RCC->AHBENR |= RCC_AHBENR_GPIOBEN; (void)RCC->AHBENR;
    GPIOB->BSRR = (3u << 5) << 16;
    GPIOB->MODER = (GPIOB->MODER & ~((3u << 10) | (3u << 12))) | (1u << 10) | (1u << 12);
    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000u);
    adc_init();
    uint32_t last = 0u, since = 0u;
    for (;;) {
        uint32_t c = ctl & 3u;
        if (c != last) { last = c; since = bench_ms; }
        if (c != 0u && (uint32_t)(bench_ms - since) >= AUTO_OFF_MS) { ctl = 0u; c = 0u; last = 0u; }
        GPIOB->BSRR = ((~c & 3u) << 5) << 16;
        GPIOB->BSRR = (c & 3u) << 5;
        adc[0] = convert(1u); adc[1] = convert(2u); adc[2] = convert(3u); ++adc[3];
        idr_snapshot = GPIOB->IDR;
    }
}
