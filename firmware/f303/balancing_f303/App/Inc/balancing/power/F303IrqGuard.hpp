#pragma once
#include "stm32f3xx_hal.h"
#include <cstdint>

namespace balancing::power {

/** @brief 全IRQを一時的に禁止する極小臨界区間ガード。Priority 0 EXTIの共有ラッチ操作のみに限定する。
 * @spec{BOARD-F303-001}
 */
class PrimaskGuard final {
public:
    PrimaskGuard() noexcept : saved_(__get_PRIMASK()) { __disable_irq(); }
    ~PrimaskGuard() { __set_PRIMASK(saved_); }
    PrimaskGuard(const PrimaskGuard&) = delete;
    PrimaskGuard& operator=(const PrimaskGuard&) = delete;
private:
    std::uint32_t saved_;
};

#if defined(__arm__)
/** @brief Priority 1以上のCAN/ADC/DMA/TIM/SysTick IRQのみを遮断し、Priority 0 EXTIを常に許可する。
 * @note NVIC優先度構成: EXTI3/4/9_5=0, CAN_RX0=1, DMA/ADC=2, TIM2=3, CAN_SCE=4, SysTick=15。
 * @spec{BOARD-F303-001}
 */
class BasepriGuard final {
public:
    static constexpr std::uint32_t kMask = 1U << (8U - __NVIC_PRIO_BITS);
    BasepriGuard() noexcept : saved_(__get_BASEPRI()) { __set_BASEPRI_MAX(kMask); }
    ~BasepriGuard() { __set_BASEPRI(saved_); }
    BasepriGuard(const BasepriGuard&) = delete;
    BasepriGuard& operator=(const BasepriGuard&) = delete;
private:
    std::uint32_t saved_;
};
#else
using BasepriGuard = PrimaskGuard;
#endif

} // namespace balancing::power
