#pragma once
#include "balancing/power/F303IrqGuard.hpp"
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
        if (!SystemCoreClock || SystemCoreClock % 1000000u) return false;
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        __DSB();
        if (DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) return false;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        __DSB();
        if (!(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk)) return false;
        cyclesPerUs_ = SystemCoreClock / 1000000u;
        lastCycle_ = DWT->CYCCNT;
        elapsedUs_ = 0;
        remCycles_ = 0;
        return true;
    }

    /** @brief 起動成功後に呼ぶ。32bit除算のみで64bit軟除算を回避し、短い排他で保護。 */
    std::uint64_t sample() noexcept {
        BasepriGuard guard;
        const auto count = DWT->CYCCNT;
        const auto delta = static_cast<std::uint32_t>(count - lastCycle_);
        lastCycle_ = count;
        std::uint32_t q = delta / cyclesPerUs_;
        std::uint32_t rem = remCycles_ + (delta - q * cyclesPerUs_);
        if (rem >= cyclesPerUs_) {
            ++q;
            rem -= cyclesPerUs_;
        }
        remCycles_ = rem;
        elapsedUs_ += q;
        return elapsedUs_;
    }
private:
    std::uint32_t cyclesPerUs_{1}, lastCycle_{}, remCycles_{};
    std::uint64_t elapsedUs_{};
};
} // namespace balancing::power
