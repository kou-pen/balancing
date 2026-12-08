#pragma once
#include "stm32f3xx_hal.h"
#include <cstdint>

namespace balancing::power {
/** @brief ADC IRQと主ループで共有するDWT単調時計 [us]。
 * @note TIM2は1kHzトリガのまま使用。HAL SysTickの位相やIRQ優先度に依存しない。
 * 32bit CYCCNTは一周回未満の間隔で読む。デバッガ停止中の実時間は測れない。
 * @spec{BOARD-F303-001}
 */
class F303Clock final {
public:
    bool start() noexcept {
        if (!SystemCoreClock || SystemCoreClock%1000000u ||
            (DWT->CTRL&DWT_CTRL_NOCYCCNT_Msk)) return false;
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        if (!(DWT->CTRL&DWT_CTRL_CYCCNTENA_Msk)) return false;
        cyclesPerUs_=SystemCoreClock/1000000u;
        lastCycle_=DWT->CYCCNT;
        elapsedCycles_=0;
        return true;
    }

    /** @brief 起動成功後に呼ぶ。IRQと主ループの64bit積算を短い排他で保護。 */
    std::uint64_t sample() noexcept {
        const auto mask=__get_PRIMASK();
        __disable_irq();
        const auto count=DWT->CYCCNT;
        elapsedCycles_+=static_cast<std::uint32_t>(count-lastCycle_);
        lastCycle_=count;
        const auto elapsed=elapsedCycles_;
        __set_PRIMASK(mask);
        return elapsed/cyclesPerUs_;
    }
private:
    std::uint32_t cyclesPerUs_{1},lastCycle_{};
    std::uint64_t elapsedCycles_{};
};
} // namespace balancing::power
