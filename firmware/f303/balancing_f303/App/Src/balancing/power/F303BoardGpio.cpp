#include "balancing/power/F303BoardGpio.hpp"
#include "main.h"

namespace balancing::power {
namespace {
// 回路 V3: U7 AND入力のPB5/PB6はHighで要求、R45/R46は10k pulldown。
// PB3/PB4はTPSのopen-drain fault、PB7は閉ループでHigh。
constexpr std::uint16_t faults = TPS_FLT_T_N_Pin | TPS_FLT_I_N_Pin;
constexpr std::uint16_t safety = faults | ESTOP_OK_Pin;
constexpr std::uint16_t enables = MCU_PRECHARGE_EN_Pin | MCU_MAIN_EN_Pin;
constexpr std::uint32_t modeMask = (3u << (5u*2u)) | (3u << (6u*2u));
constexpr std::uint32_t outputMode = (1u << (5u*2u)) | (1u << (6u*2u));
static_assert(enables == (GPIO_PIN_5 | GPIO_PIN_6), "V3 EN pin mapping");
}

void F303BoardGpio::forceOff() noexcept {
    // 同一ポートの両ENを一つのHAL reset書込みで落とす。
    // GPIOレベルとMOSFETの実際の遮断は別である。
    HAL_GPIO_WritePin(GPIOB, enables, GPIO_PIN_RESET);
}

void F303BoardGpio::captureFalling(std::uint16_t pins) noexcept {
    const auto event = static_cast<std::uint16_t>(pins & safety);
    if (!event) return;
    const auto saved = __get_PRIMASK();
    __disable_irq();
    // falling IRQなので、すでにHighへ復帰した短いパルスも保存する。
    falling_ = static_cast<std::uint16_t>(falling_ | event);
    forceOff();
    __set_PRIMASK(saved);
}

F303GpioInputs F303BoardGpio::takeInputs() noexcept {
    // 一つのIDRから全入力を採取し、保留中のEXTIも見落とさない。
    // PRはHAL ISRに消費させる。重複報告は許すが停止の消失は許さない。
    const auto levels = GPIOB->IDR;
    const auto events = falling_ | (EXTI->PR & safety);
    falling_ = 0;
    return {(levels & ESTOP_OK_Pin) != 0u && (events & ESTOP_OK_Pin) == 0u,
            (levels & faults) != faults || (events & faults) != 0u,
            (levels & BRAKE_ACTIVE_Pin) != 0u};
}

bool F303BoardGpio::applyOffOnly(const BoardOutput& output) noexcept {
    const auto saved = __get_PRIMASK();
    __disable_irq();
    // 現段階は基板上の独立導通確認が存在しないので、能動出力は一切生成しない。
    forceOff();
    const bool ok = output.accepted && !output.prechargeOn && !output.mainOn &&
                    (GPIOB->MODER & modeMask) == outputMode &&
                    (GPIOB->ODR & enables) == 0u;
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin,
                      ok && output.ledOn ? GPIO_PIN_SET : GPIO_PIN_RESET);
    __set_PRIMASK(saved);
    return ok;
}
} // namespace balancing::power
